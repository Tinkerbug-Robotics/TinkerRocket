package com.tinkerbug.tinkerrocket.app

import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.view.MotionEvent
import androidx.activity.ComponentDialog
import androidx.compose.foundation.layout.Column
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.ui.semantics.SemanticsActions
import androidx.compose.ui.semantics.SemanticsProperties
import androidx.compose.ui.test.assertIsEnabled
import androidx.compose.ui.test.assertIsNotEnabled
import androidx.compose.ui.test.assertTextContains
import androidx.compose.ui.test.hasSetTextAction
import androidx.compose.ui.test.hasText
import androidx.compose.ui.test.isDialog
import androidx.compose.ui.test.isRoot
import androidx.compose.ui.test.onNodeWithText
import androidx.compose.ui.test.performClick
import androidx.compose.ui.test.performScrollTo
import androidx.compose.ui.test.performSemanticsAction
import androidx.compose.ui.test.performTextInput
import androidx.compose.ui.test.performTextReplacement
import androidx.test.core.app.ApplicationProvider
import androidx.test.ext.junit.runners.AndroidJUnit4
import com.tinkerbug.tinkerrocket.protocol.OwnerBroadcast
import com.tinkerbug.tinkerrocket.protocol.OwnerCode
import com.tinkerbug.tinkerrocket.protocol.OwnerKey
import com.tinkerbug.tinkerrocket.session.BleAdvertisement
import com.tinkerbug.tinkerrocket.session.BleDeviceType
import com.tinkerbug.tinkerrocket.session.BleScanner
import com.tinkerbug.tinkerrocket.session.BoardOwner
import com.tinkerbug.tinkerrocket.session.BoardText.ScanRow
import com.tinkerbug.tinkerrocket.session.DiscoveredDevice
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.OwnerCodeRequest
import com.tinkerbug.tinkerrocket.session.OwnerCodeStorage
import com.tinkerbug.tinkerrocket.session.OwnerCodeStore
import com.tinkerbug.tinkerrocket.session.OwnerCodeUse
import com.tinkerbug.tinkerrocket.session.OwnerCopy
import com.tinkerbug.tinkerrocket.session.OwnerMode
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableSharedFlow
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.Shadows.shadowOf
import org.robolectric.annotation.Config
import org.robolectric.annotation.GraphicsMode
import org.robolectric.shadows.ShadowDialog

/**
 * The owner code's pages as they are drawn (docs/plans/2157-owner-code.md): the
 * code shown, sent and entered, a board whose code is lost, and what the app
 * says over other pages.  What they do to a board is tested in
 * OwnerConnectionTest.
 */
@RunWith(AndroidJUnit4::class)
class OwnerCodeScreensTest : BoardTestBench() {

    private val storage = object : OwnerCodeStorage {
        override fun loadCodes(): String? = null
        override fun saveCodes(json: String) = true
        override fun loadBoards(): String? = null
        override fun saveBoards(json: String) = Unit
    }
    private val sightings = MutableSharedFlow<BleAdvertisement>(extraBufferCapacity = 8)
    private val owners = OwnerCodeStore(storage)
    private val owner = FleetOwner(
        scope, owners, known,
        object : BleScanner { override fun advertisements() = sightings }, { fleet }, Dispatchers.Unconfined,
    )
    private val theirs = OwnerKey.of("AAAA0000")
    private val request = OwnerCodeRequest("bench", "Bench 2", isBaseStation = false, label = theirs.scanLabel)

    private fun tap(text: String) {
        compose.onNodeWithText(text).performScrollTo().performClick()
        compose.waitForIdle()
    }

    private fun tapInDialog(text: String) {
        compose.onNodeWithText(text).performClick()
        compose.waitForIdle()
    }

    private fun showShareAccess() = show { ShareAccessPage(owner, known, store, "Night Owl", onBack = {}) }
    private fun showNotices() = show { OwnerNotices(owner, "Night Owl") }

    private val codeField get() = compose.onNode(hasSetTextAction() and hasText(OwnerCopy.OWNER_CODE))
    private val typed get() = codeField.fetchSemanticsNode().config[SemanticsProperties.EditableText].text
    private val cursor get() = codeField.fetchSemanticsNode().config[SemanticsProperties.TextSelectionRange]

    private fun sees(canTakeBack: Boolean, key: OwnerKey = theirs) {
        sightings.tryEmit(
            BleAdvertisement("bench", "TR-R-2", -50, OwnerBroadcast(true, canTakeBack, key.scanLabel)),
        )
        compose.waitForIdle()
    }

    // ── Share Access ─────────────────────────────────────────────────────

    @Test
    fun protectingTheBoards_showsTheCode_andWhichBoardsHaveIt() {
        knows("a1", "Bench 2", "Beetle")
        known.markProvisioned("a1")
        knows("a2", "Not Set Up", "Beetle", boardId = 2)
        showShareAccess()
        assertEquals(1, count(OwnerCopy.NO_OWN_CODE))
        assertEquals("nothing to make new or to remove", 0, count(OwnerCopy.NEW_CODE))
        tap(OwnerCopy.PROTECT_YOUR_BOARDS)

        val own = owners.own!!
        assertEquals(1, count(OwnerCode.shown(own.code)))
        assertEquals(0, count(OwnerCopy.NO_OWN_CODE))
        assertEquals(1, count("Gets the Code When It Next Connects"))
        assertEquals(0, count("Not Set Up"))
        owners.note(BoardOwner(BoardOwner.State.CODE, own.label), "a1")
        assertEquals(1, count("Has the Code"))
        assertEquals(1, count(OwnerCopy.BOARDS_FOOTER))
    }

    @Test
    fun aNewCode_andNoCode_areAskedAboutFirst() {
        val first = owners.makeOwn()!!
        knows("a1", "Bench 2", "Beetle")
        known.markProvisioned("a1")
        owners.note(BoardOwner(BoardOwner.State.CODE, first.label), "a1")
        showShareAccess()
        tap(OwnerCopy.NEW_CODE)
        assertEquals(1, count(OwnerCopy.NEW_CODE_WARNING))
        tapInDialog("Cancel")
        assertEquals(first, owners.own)
        tap(OwnerCopy.NEW_CODE)
        tapInDialog(OwnerCopy.MAKE_NEW_CODE)
        assertNotEquals(first, owners.own)
        assertEquals(1, count(OwnerCode.shown(owners.own!!.code)))
        assertEquals(1, count("Gets the New Code When It Next Connects"))

        tap(OwnerCopy.REMOVE_OWNER)
        tapInDialog(OwnerCopy.REMOVE_CONFIRM)
        assertEquals(OwnerMode.OFF, owners.mode.value)
        assertEquals(1, count(OwnerCopy.PROTECT_YOUR_BOARDS))
        assertEquals("until it has dropped it", 1, count("Loses the Code When It Next Connects"))
    }

    /** For a code entered by mistake: the boards keep it. */
    @Test
    fun forgettingTheCode_isAskedAboutFirst() {
        owners.add("K7QF2MRX", OwnerCodeUse.MINE, null)
        showShareAccess()
        assertEquals("no board to say it of", 0, count(OwnerCopy.BOARDS_FOOTER))
        tap(OwnerCopy.FORGET_CODE)
        assertEquals(1, count(OwnerCopy.FORGET_WARNING))
        tapInDialog("Cancel")
        assertEquals(1, owners.codes.value.size)
        tap(OwnerCopy.FORGET_CODE)
        tapInDialog(OwnerCopy.FORGET_CONFIRM)
        assertEquals(emptyList<Any>(), owners.codes.value)
        assertEquals(OwnerMode.UNDECIDED, owners.mode.value)
        assertEquals(listOf(1, 0), listOf(OwnerCopy.PROTECT_YOUR_BOARDS, OwnerCopy.FORGET_CODE).map(::count))
    }

    @Test
    fun theCodesOfOthers() {
        owners.add("AAAA0000", OwnerCodeUse.TODAY, "Dana")
        showShareAccess()
        assertEquals(1, count("Shared by Dana"))
        assertEquals(1, count(OwnerCopy.GIVEN_TODAY))
        assertEquals("not the user's to show", 0, count("AAAA-0000"))
        tap(OwnerCopy.REMOVE_GIVEN)
        assertEquals(0, count("Shared by Dana"))

        tap(OwnerCopy.ENTER_A_CODE)
        assertEquals("no board is meant", 0, count(OwnerCopy.LOST_CODE))
        codeField.performTextReplacement("k7qf 2mrx")
        tap(OwnerCopy.ALWAYS)
        tap(OwnerCopy.SAVE)
        assertEquals("its page closes", 0, count(OwnerCopy.KEEP_HEADER))
        assertEquals("K7QF2MRX", owners.codes.value.single().code)
        assertNull(owners.codes.value.single().untilMs)
    }

    // ── Entering a code ──────────────────────────────────────────────────

    /** Typed one by one, with the dash put in by the app: the cursor stays behind what was typed. */
    @Test
    fun theDashComesByItself() {
        owner.ask(request)
        showNotices()
        for (c in "k7qf2mrx") codeField.performTextInput(c.toString())
        assertEquals("K7QF-2MRX", typed)
        assertEquals(9, cursor.end)
    }

    @Test
    fun aMessageIsPasted_andOpensTheBoard() {
        owner.ask(request)
        showNotices()
        assertEquals(1, count(OwnerCopy.enterIntro("Bench 2")))
        codeField.performTextReplacement(OwnerCopy.message("K7QF2MRX", "Night Owl"))
        assertEquals("K7QF-2MRX", typed)
        assertEquals("Night Owl", field(OwnerCopy.FROM_LABEL))
        tap(OwnerCopy.CONNECT)
        assertEquals(1, count(OwnerCopy.WRONG_CODE))
        assertEquals(emptyList<Any>(), owners.codes.value)
        codeField.performTextReplacement("AAAA")
        assertEquals(0, count(OwnerCopy.WRONG_CODE))
        tap(OwnerCopy.CONNECT)
        assertEquals(1, count(OwnerCopy.INCOMPLETE))
        codeField.performTextReplacement("aaaa-0000")
        tap(OwnerCopy.CONNECT)
        assertEquals("its page closes", 0, count(OwnerCopy.KEEP_HEADER))
        assertTrue("bench" in fleet.devices.value)
        assertEquals("Shared by Night Owl", owners.scanText(OwnerBroadcast(true, false, theirs.scanLabel)))
    }

    @Test
    fun theUsersOwnCode_isNotFromSomebody() {
        owner.ask(request.copy(changed = true, label = null))
        showNotices()
        assertEquals(1, count(OwnerCopy.changedIntro("Bench 2")))
        tap(OwnerCopy.MINE)
        assertEquals(0, count(OwnerCopy.FROM_LABEL))
        codeField.performTextReplacement("AAAA0000")
        tap(OwnerCopy.CONNECT)
        assertEquals("AAAA0000", owners.own?.code)
    }

    // ── A lost code ──────────────────────────────────────────────────────

    @Test
    fun aBoardIsTakenBack_onlyAfterItsBatteryWasReconnected() {
        owner.ask(request)
        showNotices()
        tap(OwnerCopy.LOST_CODE)
        for (step in OwnerCopy.lostSteps(isBaseStation = false)) assertEquals(step, 1, count(step))
        compose.onNodeWithText(OwnerCopy.MAKE_IT_MINE).assertIsNotEnabled()
        assertEquals(1, count(OwnerCopy.LOST_WAITING))
        sees(canTakeBack = false)
        compose.onNodeWithText(OwnerCopy.MAKE_IT_MINE).assertIsNotEnabled()
        sees(canTakeBack = true)
        assertEquals(1, count(OwnerCopy.LOST_READY))
        compose.onNodeWithText(OwnerCopy.MAKE_IT_MINE).assertIsEnabled()
        tap(OwnerCopy.MAKE_IT_MINE)
        assertEquals(1, count(OwnerCopy.LOST_CONNECTING))
        assertEquals(FleetOwner.TakeBack("bench", FleetOwner.TakeBack.State.CONNECTING), owner.takeBack.value)
        // Left: it does not take the board later.
        tap("← Back")
        assertNull(owner.takeBack.value)
        assertEquals(1, count(OwnerCopy.KEEP_HEADER))
    }

    // ── What the app says on the page, and what that opens ───────────────

    private fun showPage() = show {
        Column { OwnerLines(owner) }
        OwnerNotices(owner, "Night Owl")
    }

    /** Nothing opens by itself (user, 2026-12-30). */
    private fun nothingIsOpen() = assertEquals(0, compose.onAllNodes(isDialog()).fetchSemanticsNodes().size)

    @Test
    fun theQuestion_andTheNewCode() {
        val board = Board("a1")
        board.reports()
        board.hasNoOwner()
        known.markProvisioned("a1")
        showPage()
        owner.takeOwnerStep(board.session)
        assertEquals(1, count(OwnerCopy.PROTECT_TITLE))
        nothingIsOpen()
        tapInDialog(OwnerCopy.PROTECT)
        assertEquals(0, count(OwnerCopy.PROTECT_TITLE))
        assertEquals(1, count(OwnerCopy.NEW_CODE_TITLE))
        assertEquals(1, count(OwnerCode.shown(owners.own!!.code)))
        tapInDialog("Done")
        assertEquals(0, count(OwnerCopy.NEW_CODE_TITLE))
    }

    @Test
    fun theQuestion_isOverWithNotNow() {
        val board = Board("a1")
        board.reports()
        board.hasNoOwner()
        known.markProvisioned("a1")
        showPage()
        owner.takeOwnerStep(board.session)
        tapInDialog(OwnerCopy.NOT_NOW)
        assertEquals(0, count(OwnerCopy.PROTECT_TITLE))
        assertNull(owners.own)
    }

    /** The first board gets a code without a question.  The page says so, and a tap shows it. */
    @Test
    fun aCodeThatTheAppMade_isShownForATap() {
        val board = Board("a1")
        board.reports()
        board.hasNoOwner()
        known.markProvisioned("a1")
        showPage()
        owner.boardWasSetUp(board.session)
        assertEquals(1, count(OwnerCopy.NEW_CODE_LINE))
        nothingIsOpen()
        tapInDialog(OwnerCopy.SHOW_CODE)
        assertEquals(1, count(OwnerCode.shown(owners.own!!.code)))
        assertEquals(0, count(OwnerCopy.NEW_CODE_LINE))
    }

    // ── The scan list ────────────────────────────────────────────────────

    @Test
    fun aBoardThatNeedsACode_asksForItInsteadOfConnecting() {
        val row = ScanRow(BleDeviceType.ROCKET, "Beetle")
        fun board(key: OwnerKey?) = DiscoveredDevice(
            "bench", "Bench 2", rssi = -50, knownType = null,
            owner = OwnerBroadcast(key != null, false, key?.scanLabel ?: "0000"),
        )
        fun showRow(device: DiscoveredDevice) = show {
            CompositionLocalProvider(LocalFleetOwner provides owner) { DeviceRow(device, row) {} }
        }
        showRow(board(null))
        assertEquals(0, count(OwnerCopy.NEEDS_CODE))
        showRow(board(theirs))
        assertEquals(1, count(OwnerCopy.NEEDS_CODE))
        owners.add("AAAA0000", OwnerCodeUse.TODAY, "Dana")
        assertEquals("at once", 1, count("Shared by Dana"))
        showRow(board(owners.makeOwn()!!.key))
        assertEquals(1, count(OwnerCopy.YOURS))
    }

    // ── The QR code, and what leaves the app ─────────────────────────────

    /** As a camera gives it: brightness, in rows with something behind them. */
    private fun read(picture: Bitmap): OwnerCode.Found? {
        val stride = picture.width + 13
        val light = ByteArray(stride * picture.height)
        for (y in 0 until picture.height) {
            for (x in 0 until picture.width) light[y * stride + x] = Color.red(picture.getPixel(x, y)).toByte()
        }
        return QrCode.read(light, stride, picture.width, picture.height)?.let(OwnerCode::find)
    }

    @Test
    fun theQrCode_isReadBack() {
        for (from in listOf("Night Owl", "Zoë’s Käfer", null)) {
            val text = OwnerCopy.message("K7QF2MRX", from, forQr = true)
            assertEquals(OwnerCode.Found("K7QF2MRX", from), read(QrCode.image(text)))
        }
        assertNull(read(Bitmap.createBitmap(64, 64, Bitmap.Config.ARGB_8888)))
    }

    @Test
    @GraphicsMode(GraphicsMode.Mode.NATIVE)
    fun thePrintedPage_fitsItsPaper() {
        for ((width, height) in listOf(468 to 648, 451 to 698, 252 to 372)) {
            val page = Bitmap.createBitmap(width * 2, height * 2, Bitmap.Config.ARGB_8888)
            page.eraseColor(Color.WHITE)
            OwnerCodeOut.draw(Canvas(page).apply { scale(2f, 2f) }, width, "K7QF2MRX", "Night Owl")
            assertEquals("$width", OwnerCode.Found("K7QF2MRX", "Night Owl"), read(page))
            val last = IntArray(page.width).also { page.getPixels(it, 0, page.width, 0, page.height - 1, page.width, 1) }
            assertTrue("$width: down to the edge", last.all { it == Color.WHITE })
        }
    }

    @Test
    fun theCodeIsSentAsAMessage() {
        owners.makeOwn()
        showShareAccess()
        tap(OwnerCopy.SEND_MESSAGE)
        val chooser = shadowOf(ApplicationProvider.getApplicationContext<android.app.Application>()).nextStartedActivity
        @Suppress("DEPRECATION")
        val send = chooser.getParcelableExtra<Intent>(Intent.EXTRA_INTENT)!!
        assertEquals(OwnerCopy.message(owners.own!!.code, "Night Owl"), send.getStringExtra(Intent.EXTRA_TEXT))
    }

    // ── Room for it all ──────────────────────────────────────────────────

    @Test
    @Config(qualifiers = "w320dp-h640dp-hdpi", fontScale = 2f)
    @GraphicsMode(GraphicsMode.Mode.NATIVE)   // text as wide as it is
    fun nothingIsCut_onASmallPhoneWithLargeText() {
        fun whole(page: String) {
            compose.waitForIdle()
            assertTrue(compose.onAllNodes(isRoot()).fetchSemanticsNodes().isNotEmpty())
            assertEquals(page, emptyList<String>(), compose.cut() + compose.broken())
        }
        knows("a1", "Bench 2", "Beetle")
        known.markProvisioned("a1")
        owners.makeOwn()
        owners.add("AAAA0000", OwnerCodeUse.TODAY, "Dana")
        showShareAccess()
        whole("Share Access")
        owner.ask(request)
        showNotices()
        codeField.performTextReplacement("K7QF2MRX")
        whole("Enter")
        tap(OwnerCopy.LOST_CODE)
        whole("Lost Code")
    }

    @Test
    fun aPastedMessage_bringsItsSender() {
        show { EnterOwnerCodeDialog(owner, request) {} }
        val message = OwnerCopy.message(code = "K7QF2MRX", from = "Bob's Rockets")
        val clipboard = ApplicationProvider.getApplicationContext<Context>().getSystemService(ClipboardManager::class.java)
        compose.runOnUiThread { clipboard.setPrimaryClip(ClipData.newPlainText("", message)) }
        codeField.performClick()
        codeField.performSemanticsAction(SemanticsActions.PasteText)
        compose.waitForIdle()
        codeField.assertTextContains("K7QF-2MRX")
        compose.onNodeWithText("Bob's Rockets").assertExists()
    }

    /** The swipe that leaves the app starts below the page: whoever gets the code from a message comes back to it. */
    @Test
    fun aTouchBesideThePage_doesNotCloseIt() {
        var closed = 0
        show { EnterOwnerCodeDialog(owner, request) { closed++ } }
        val dialog = ShadowDialog.getLatestDialog() as ComponentDialog
        compose.runOnUiThread {
            for (action in listOf(MotionEvent.ACTION_DOWN, MotionEvent.ACTION_UP)) {
                dialog.dispatchTouchEvent(MotionEvent.obtain(0, 0, action, 20f, 100_000f, 0))
            }
        }
        compose.waitForIdle()
        assertEquals(0, closed)
        compose.runOnUiThread { dialog.onBackPressedDispatcher.onBackPressed() }
        compose.waitForIdle()
        assertEquals(1, closed)
    }
}
