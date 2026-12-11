package com.tinkerbug.tinkerrocket.app

import android.content.SharedPreferences
import com.tinkerbug.tinkerrocket.session.FlightAnnouncer

/**
 * The voice callout setting on disk (iOS `FlightAnnouncer.storedEnabled` twin).
 * A phone that never set it reads [FlightAnnouncer.ENABLED_BY_DEFAULT] (on);
 * a stored on or off always wins.
 */
internal object VoicePrefs {
    const val FILE: String = "announcer"

    fun stored(prefs: SharedPreferences): Boolean =
        prefs.getBoolean(FlightAnnouncer.ENABLED_KEY, FlightAnnouncer.ENABLED_BY_DEFAULT)

    fun save(prefs: SharedPreferences, enabled: Boolean) {
        prefs.edit().putBoolean(FlightAnnouncer.ENABLED_KEY, enabled).apply()
    }
}
