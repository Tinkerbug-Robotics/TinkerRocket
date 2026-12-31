package com.tinkerbug.tinkerrocket.app

import androidx.compose.runtime.mutableStateMapOf
import com.tinkerbug.tinkerrocket.session.DownloadFailure
import com.tinkerbug.tinkerrocket.session.DownloadResult

/**
 * Why the last download of a file failed, by the name it is cached under
 * (#2157, T08-S2). Kept outside the screen: when the connection drops, the
 * Files page closes, and the reason has to be there after reconnecting. Until
 * the app is closed. iOS twin: DownloadFailures in FilesText.swift.
 */
internal object DownloadFailures {
    private val reasons = mutableStateMapOf<String, DownloadFailure>()

    operator fun get(cachedName: String): DownloadFailure? = reasons[cachedName]

    fun note(reason: DownloadFailure?, cachedName: String) {
        if (reason == null) reasons.remove(cachedName) else reasons[cachedName] = reason
    }

    fun clear() = reasons.clear()
}

/** Null for a download that worked. */
internal fun DownloadResult.failure(): DownloadFailure? = when (this) {
    is DownloadResult.Success -> null
    DownloadResult.Aborted -> DownloadFailure.STOPPED
    DownloadResult.Incomplete -> DownloadFailure.INCOMPLETE
    DownloadResult.NoAnswer -> DownloadFailure.NO_ANSWER
    DownloadResult.Disconnected -> DownloadFailure.DROPPED
    DownloadResult.Busy -> DownloadFailure.BUSY
    DownloadResult.NotConnected -> DownloadFailure.NOT_CONNECTED
}

