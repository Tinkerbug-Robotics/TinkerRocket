package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.Context
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * Voice callouts are on until the user turns them off. A phone that never set
 * the switch reads on; a stored off or on keeps its value. Same cases as iOS
 * VoiceDefaultTests.
 */
@RunWith(AndroidJUnit4::class)
class VoicePrefsTest {

    private val prefs = ApplicationProvider.getApplicationContext<Application>()
        .getSharedPreferences(VoicePrefs.FILE, Context.MODE_PRIVATE)

    @Before
    fun clean() {
        prefs.edit().clear().commit()
    }

    @Test
    fun neverSet_readsOn() {
        assertTrue(VoicePrefs.stored(prefs))
    }

    @Test
    fun storedOff_staysOff() {
        VoicePrefs.save(prefs, false)
        assertFalse(VoicePrefs.stored(prefs))
    }

    @Test
    fun storedOn_staysOn() {
        VoicePrefs.save(prefs, true)
        assertTrue(VoicePrefs.stored(prefs))
    }

    @Test
    fun keyMatchesIos() {
        VoicePrefs.save(prefs, false)
        assertTrue(prefs.contains("voiceAnnouncementsEnabled"))
    }
}
