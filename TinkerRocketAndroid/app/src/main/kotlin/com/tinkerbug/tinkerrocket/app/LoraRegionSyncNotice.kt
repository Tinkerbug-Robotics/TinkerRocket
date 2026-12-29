package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.LoraRegionSyncer
import kotlinx.coroutines.delay

/**
 * At the top of the dashboard: what the app did about a base station and a
 * rocket on different LoRa regions, or the question it can't answer itself
 * ([LoraRegionSyncer]). iOS twin: LoraRegionSyncNotice.swift.
 */
@Composable
internal fun LoraRegionSyncNotice(
    sessions: List<DeviceSession>,
    syncer: LoraRegionSyncer = remember { LoraRegionSyncer() },
) {
    val now by rememberUpdatedState(sessions)
    LaunchedEffect(syncer) {
        while (true) {
            syncer.run(now, System.currentTimeMillis())
            delay(2_000)
        }
    }
    val notices by syncer.notices.collectAsState()
    notices.forEach { notice -> LoraRegionNoticeCard(notice) { syncer.choose(it, sessions) } }
}

@Composable
internal fun LoraRegionNoticeCard(notice: LoraRegionSyncer.Notice, onChoose: (LoraRegionSyncer.Choice) -> Unit) {
    val color = if (notice.warn) TrTheme.colors.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant
    Column(Modifier.fillMaxWidth().padding(horizontal = 4.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.Top) {
            Icon(
                if (notice.warn) Icons.Filled.Warning else Icons.Filled.CheckCircle, null,
                tint = color, modifier = Modifier.size(14.dp),
            )
            Text(notice.text, style = MaterialTheme.typography.labelMedium, color = color)
        }
        if (notice.choices.isNotEmpty()) {
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                notice.choices.forEach { c -> OutlinedButton(onClick = { onChoose(c) }) { Text(c.title) } }
            }
        }
    }
}
