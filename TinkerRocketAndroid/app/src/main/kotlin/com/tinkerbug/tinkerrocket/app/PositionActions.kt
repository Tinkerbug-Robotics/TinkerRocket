package com.tinkerbug.tinkerrocket.app

import android.content.ClipData
import android.content.Intent
import android.net.Uri
import androidx.compose.runtime.Composable
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.ui.platform.ClipEntry
import androidx.compose.ui.platform.LocalClipboard
import androidx.compose.ui.platform.LocalContext
import androidx.core.net.toUri
import java.util.Locale
import kotlinx.coroutines.launch

/**
 * What can be done with a position in words: the Recovery card's buttons, the
 * map plate's menu, and a saved landing's.
 */
internal class PositionActions(
    val copy: (String) -> Unit,
    val share: (String) -> Unit,
    /** In a map app, with a name on the pin. False when the phone has none. */
    val openInMaps: (lat: Double, lon: Double, name: String) -> Boolean,
)

@Composable
internal fun positionActions(): PositionActions {
    val clipboard = LocalClipboard.current
    val scope = rememberCoroutineScope()
    val context = LocalContext.current
    return PositionActions(
        copy = { text -> scope.launch { clipboard.setClipEntry(ClipEntry(ClipData.newPlainText("Position", text))) } },
        share = { text ->
            val send = Intent(Intent.ACTION_SEND).setType("text/plain").putExtra(Intent.EXTRA_TEXT, text)
            context.startActivity(Intent.createChooser(send, null))
        },
        openInMaps = { lat, lon, name ->
            val at = String.format(Locale.ROOT, "%.6f,%.6f", lat, lon)
            val open = Intent(Intent.ACTION_VIEW, "geo:$at?q=$at(${Uri.encode(name)})".toUri())
            runCatching { context.startActivity(open) }.isSuccess
        },
    )
}
