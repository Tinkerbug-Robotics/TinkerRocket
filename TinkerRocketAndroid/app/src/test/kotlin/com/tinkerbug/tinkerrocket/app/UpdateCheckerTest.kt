package com.tinkerbug.tinkerrocket.app

import android.app.Application
import android.content.Context
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.AppEdition
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith

/**
 * The front page's "Update available" is the dev edition's (#2157 `T10-S4`):
 * what GitHub holds is the dev edition's APK. The store edition asks GitHub
 * nothing, and shows nothing that an earlier build found and stored. The
 * edition is passed in, so both are checked from either build.
 */
@RunWith(AndroidJUnit4::class)
class UpdateCheckerTest {

    private val app = ApplicationProvider.getApplicationContext<Application>()
    private val prefs = app.getSharedPreferences("update_check", Context.MODE_PRIVATE)

    /** What GitHub answers: one release, far ahead of any build. */
    private val releases = """
        [{"tag_name": "android-v99.0.0", "draft": false, "prerelease": false,
          "html_url": "https://example.invalid/releases/android-v99.0.0",
          "assets": [{"name": "TinkerRocket-v99.0.0.apk"}]}]
    """.trimIndent()

    private var asked = 0

    private fun checker(edition: AppEdition) = UpdateChecker(app, edition) { asked++; releases }

    @Before
    fun clean() {
        prefs.edit().clear().commit()
    }

    /** As a build before the rule left it, in either edition. */
    private fun storeAFoundUpdate() {
        prefs.edit()
            .putString("found_version", "99.0.0")
            .putString("found_tag", "android-v99.0.0")
            .putString("found_url", "https://example.invalid/releases/android-v99.0.0")
            .commit()
    }

    @Test
    fun theDevEdition_asksGitHub_andOffersWhatItFinds() = runBlocking {
        val checker = checker(AppEdition.DEV)
        assertNull(checker.available.value)
        checker.checkThrottled()
        assertEquals(1, asked)
        assertEquals("99.0.0", checker.available.value?.versionName)
    }

    @Test
    fun theDevEdition_keepsAnUpdateItFoundBefore() {
        storeAFoundUpdate()
        assertEquals("99.0.0", checker(AppEdition.DEV).available.value?.versionName)
    }

    @Test
    fun theStoreEdition_neverAsksGitHub() = runBlocking {
        val checker = checker(AppEdition.STORE)
        checker.checkThrottled()
        assertEquals(0, asked)
        assertNull(checker.available.value)
    }

    @Test
    fun theStoreEdition_offersNothingThatWasStoredBefore() = runBlocking {
        storeAFoundUpdate()
        val checker = checker(AppEdition.STORE)
        assertNull(checker.available.value)
        checker.checkThrottled()
        assertNull(checker.available.value)
    }
}
