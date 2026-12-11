package com.tinkerbug.tinkerrocket.app

import android.content.Context
import android.net.Uri
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import com.tinkerbug.tinkerrocket.session.RocketPackageInbox
import java.io.ByteArrayOutputStream
import java.io.InputStream

/*
 * A .trfw another app opens in this one (docs/plans/rocket-firmware-bundle.md).
 * MainActivity reads the file into [RocketPackageInbox]; this says where it
 * waits; the rocket update card on the firmware screen of a connected rocket
 * takes it. iOS twin: RocketPackageOpening in TinkerRocketAppApp.swift.
 */

/**
 * Larger than any package: two images of a few megabytes. The intent filter
 * offers the app for any zip or untyped file, and a file past this is not
 * read into memory at all (iOS reads whatever arrives; only a .trfw reaches it).
 */
internal const val MAX_ROCKET_PACKAGE_BYTES: Int = 32 * 1024 * 1024

/** The file at [uri], or null when it cannot be read or is too large to be a package. */
internal fun readRocketPackageFile(context: Context, uri: Uri): ByteArray? = runCatching {
    context.contentResolver.openInputStream(uri)?.use { readCapped(it, MAX_ROCKET_PACKAGE_BYTES) }
}.getOrNull()

/** All of [input], or null once it passes [max] bytes. */
internal fun readCapped(input: InputStream, max: Int): ByteArray? {
    val out = ByteArrayOutputStream()
    val buf = ByteArray(64 * 1024)
    while (true) {
        val n = input.read(buf)
        if (n < 0) break
        if (out.size() + n > max) return null
        out.write(buf, 0, n)
    }
    return out.toByteArray()
}

/** The inbox's notice, as iOS shows it: titled "Rocket firmware", one OK. */
@Composable
internal fun RocketPackageNotice(inbox: RocketPackageInbox) {
    val notice by inbox.notice.collectAsState()
    val text = notice ?: return
    AlertDialog(
        onDismissRequest = { inbox.dismissNotice() },
        title = { Text("Rocket firmware") },
        text = { Text(text) },
        confirmButton = { TextButton(onClick = { inbox.dismissNotice() }) { Text("OK") } },
    )
}
