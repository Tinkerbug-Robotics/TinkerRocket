package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrCard
import com.tinkerbug.tinkerrocket.app.theme.TrCompactButton
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.RestoredFlight
import com.tinkerbug.tinkerrocket.session.StatusLevel

/**
 * Over the dashboard's cards while the board flies a flight that it took up
 * again after a restart, with the button that asks it to end that flight
 * (#2157 T03-S8; [RestoredFlight]).  iOS twin: `RestoredFlightCard`.
 */
@Composable
internal fun RestoredFlightCard(text: String, answer: RestoredFlight.Answer?, onEnd: () -> Unit) {
    var asking by rememberSaveable { mutableStateOf(false) }
    val tr = TrTheme.colors
    TrCard {
        Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text(text, style = MaterialTheme.typography.bodyMedium, color = tr.statusBad)
            TrCompactButton(
                RestoredFlight.BUTTON, tr.statusBad, onClick = { asking = true }, enabled = answer?.isOpen != true,
            )
            answer?.let(RestoredFlight::line)?.let {
                Text(
                    it.text, style = MaterialTheme.typography.bodySmall,
                    color = if (it.level == StatusLevel.CAUTION) tr.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
    if (asking) {
        AlertDialog(
            onDismissRequest = { asking = false },
            title = { Text(RestoredFlight.ASK_TITLE) },
            text = { Text(RestoredFlight.ASK_TEXT) },
            confirmButton = {
                TextButton(onClick = { asking = false; onEnd() }) { Text(RestoredFlight.CONFIRM, color = tr.statusBad) }
            },
            dismissButton = { TextButton(onClick = { asking = false }) { Text("Cancel") } },
        )
    }
}
