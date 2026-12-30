package com.tinkerbug.tinkerrocket.app

import android.view.HapticFeedbackConstants
import android.view.View
import androidx.compose.runtime.Composable
import androidx.compose.runtime.remember
import androidx.compose.ui.platform.LocalView
import com.tinkerbug.tinkerrocket.session.HapticKind
import com.tinkerbug.tinkerrocket.session.HapticTap

/**
 * Vibrates for a tap that does something ([HapticTap], #2157 `GAP-E15`).  Through
 * the view, so the phone's own touch-vibration setting decides and the app needs
 * no permission.  iOS twin: Haptics.swift.
 */
@Composable
internal fun rememberHaptics(): (HapticTap) -> Unit {
    val view = LocalView.current
    return remember(view) { { tap -> view.vibrate(tap.kind) } }
}

internal fun View.vibrate(kind: HapticKind) {
    performHapticFeedback(
        when (kind) {
            HapticKind.TAP -> HapticFeedbackConstants.VIRTUAL_KEY
            HapticKind.FIRM -> HapticFeedbackConstants.LONG_PRESS
            HapticKind.WARNING -> HapticFeedbackConstants.REJECT
        },
    )
}
