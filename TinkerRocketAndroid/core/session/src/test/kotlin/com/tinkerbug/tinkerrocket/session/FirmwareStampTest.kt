package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1676 item 5: the board/firmware line on a relayed rocket's header and the
 * fleet's "Firmware differs" line. The first three cases are ports of iOS
 * MultiRocketWireTests' firmware-stamp cases; the fleet half (which units are
 * compared) is in FleetSessionCompositionTest.
 */
class FirmwareStampTest {

    private val now = 1_800_000_000_000L
    private val day = 86_400_000L

    /** A record whose firmware/boards were written [agoMs] before [now]. */
    private fun record(
        ocFirmware: String? = null,
        fcFirmware: String? = null,
        ocBoard: String? = null,
        fcBoard: String? = null,
        seenAgoMs: Long? = null,
        lastSeenAgoMs: Long? = null,
    ) = KnownDevice(
        unitID = "aaa",
        ocFirmware = ocFirmware,
        fcFirmware = fcFirmware,
        ocBoard = ocBoard,
        fcBoard = fcBoard,
        firmwareSeenRefSeconds = seenAgoMs?.let { refSeconds(now - it) },
        lastSeenRefSeconds = lastSeenAgoMs?.let { refSeconds(now - it) },
    )

    private fun refSeconds(epochMs: Long): Double =
        epochMs / 1000.0 - KnownDevice.REFERENCE_DATE_EPOCH_SECONDS

    // ── iOS MultiRocketWireTests ─────────────────────────────────────────

    @Test
    fun gitSha_isThePartBeforeDirtyBoardBenchAndDate() {
        assertEquals("ee4fe786", FirmwareStamp.gitSha("ee4fe786+20261019-1830"))
        assertEquals("ee4fe786", FirmwareStamp.gitSha("ee4fe786-dirty+20261019-1830"))
        assertEquals("ee4fe786", FirmwareStamp.gitSha("ee4fe786-dirty-v9-bench+20261019-1830"))
        assertEquals("ee4fe786", FirmwareStamp.gitSha("ee4fe786-m1+20261019-1830"))
        assertNull(FirmwareStamp.gitSha(""))
        assertNull(FirmwareStamp.gitSha("unknown"))
        assertNull(FirmwareStamp.gitSha(null))
    }

    @Test
    fun mismatchLine_onlyWhenCommitsDiffer() {
        val same = listOf(
            FirmwareStamp.Unit("Base 1", "ee4fe786-v9+20261019-1830"),
            FirmwareStamp.Unit("Booster", "ee4fe786-dirty-v9-bench+20261019-1900"),
            FirmwareStamp.Unit("Dart", null),
        )
        assertNull(FirmwareStamp.mismatchLine(same), "dirty, board and bench suffixes are not a mismatch")

        val differ = same + FirmwareStamp.Unit("Pad Rocket", "ab12cd34-v7+20261001-0900")
        assertEquals(
            "Firmware differs — ee4fe786: Base 1, Booster · ab12cd34: Pad Rocket",
            FirmwareStamp.mismatchLine(differ),
        )
    }

    @Test
    fun identityLine_boardFirmwareAndProvenance() {
        assertNull(FirmwareStamp.identityLine(record(), now), "nothing known, nothing shown")

        val v9 = "ee4fe786-v9+20261019-1830"
        val rec = record(ocFirmware = v9, fcFirmware = v9, ocBoard = "v9", fcBoard = "v9", seenAgoMs = 2 * day)
        assertEquals(
            "Board v9 · fw ee4fe786 · last seen over Bluetooth 2 days ago",
            FirmwareStamp.identityLine(rec, now),
        )

        // Unprovisioned OC: fall back to the image's board.
        val split = rec.copy(fcFirmware = "ab12cd34-v9+20261001-0900", ocBoard = null)
        assertTrue(
            FirmwareStamp.identityLine(split, now)!!.startsWith("Board v9 · OC fw ee4fe786 / FC fw ab12cd34"),
        )
    }

    // ── The rest of the line ─────────────────────────────────────────────

    @Test
    fun identityLine_namesBothBoardsWhenTheyDiffer() {
        val rec = record(ocBoard = "V10", fcBoard = "M2", fcFirmware = "ab12cd34+20261001-0900", seenAgoMs = 5_000)
        assertEquals(
            "OC V10 / FC M2 · FC fw ab12cd34 · last seen over Bluetooth 5 seconds ago",
            FirmwareStamp.identityLine(rec, now),
        )
        assertEquals(
            "Board v10 · last seen over Bluetooth 5 seconds ago",
            FirmwareStamp.identityLine(record(ocBoard = "v10", fcBoard = "V10", seenAgoMs = 5_000), now),
            "board names compare case-insensitively",
        )
    }

    @Test
    fun identityLine_agesFromLastSeen_whenFirmwareWasNeverStamped() {
        // A record from before #1676 learns its boards on the next link, but
        // an older copy may carry only lastSeen.
        assertEquals(
            "Board v9 · last seen over Bluetooth 3 hours ago",
            FirmwareStamp.identityLine(record(ocBoard = "v9", lastSeenAgoMs = 3 * 3_600_000L), now),
        )
        assertEquals(
            "Board v9 · last seen over Bluetooth",
            FirmwareStamp.identityLine(record(ocBoard = "v9"), now),
        )
    }

    @Test
    fun relative_largestWholeUnit_singularAtOne() {
        assertEquals("0 seconds ago", FirmwareStamp.relative(now, now))
        assertEquals("1 second ago", FirmwareStamp.relative(now - 1_000, now))
        assertEquals("59 seconds ago", FirmwareStamp.relative(now - 59_999, now))
        assertEquals("1 minute ago", FirmwareStamp.relative(now - 60_000, now))
        assertEquals("1 hour ago", FirmwareStamp.relative(now - 3_600_000, now))
        assertEquals("6 days ago", FirmwareStamp.relative(now - 6 * day, now))
        assertEquals("1 week ago", FirmwareStamp.relative(now - 7 * day, now))
        assertEquals("2 months ago", FirmwareStamp.relative(now - 61 * day, now))
        assertEquals("1 year ago", FirmwareStamp.relative(now - 400 * day, now))
        assertEquals("0 seconds ago", FirmwareStamp.relative(now + 5_000, now), "a clock step back is not the future")
    }
}
