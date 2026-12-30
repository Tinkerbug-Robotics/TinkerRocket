package com.tinkerbug.tinkerrocket.app

import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.platform.LocalView
import com.tinkerbug.tinkerrocket.session.FleetAlerts
import com.tinkerbug.tinkerrocket.session.HapticKind

/**
 * A rocket is in the air and its flight computer did not detect the launch
 * (#2157 `GAP-B10`): said over whatever page is up, until the flier closes it.
 * iOS twin: FleetAlerts.swift's `TopAlert`.
 */
@Composable
internal fun MissedLaunchAlert(alerts: FleetAlerts) {
    val shown by alerts.notice.collectAsState()
    val notice = shown ?: return
    val view = LocalView.current
    LaunchedEffect(notice) { view.vibrate(HapticKind.WARNING) }
    AlertDialog(
        onDismissRequest = { alerts.dismiss() },
        title = { Text(notice.title) },
        text = { Text(notice.text) },
        confirmButton = { TextButton(onClick = { alerts.dismiss() }) { Text("OK") } },
    )
}
