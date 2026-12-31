package com.tinkerbug.tinkerrocket.session

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/**
 * #1676 item 5: the board/firmware line on a relayed rocket's header and the
 * fleet's "Firmware versions differ" line. The first three cases are ports of iOS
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
        // #2157, T10-S8: which units, and where; no commit. Booster's is a
        // developer's build, so nobody is called older (FirmwareMismatchTest
        // has the rest).
        assertEquals(
            "Firmware versions differ: Base 1, Booster, and Pad Rocket are not on the same release. " +
                "Update them all in Settings › Firmware.",
            FirmwareStamp.mismatchLine(differ),
        )
    }

    @Test
    fun identityLine_boardAndFirmware() {
        assertNull(FirmwareStamp.identityLine(record()), "nothing known, nothing shown")

        val v9 = "ee4fe786-v9+20261019-1830"
        val rec = record(ocFirmware = v9, fcFirmware = v9, ocBoard = "v9", fcBoard = "v9", seenAgoMs = 2 * day)
        assertEquals("Board v9 · fw ee4fe786", FirmwareStamp.identityLine(rec))

        // Unprovisioned OC: fall back to the image's board.
        val split = rec.copy(fcFirmware = "ab12cd34-v9+20261001-0900", ocBoard = null)
        assertEquals("Board v9 · OC fw ee4fe786 / FC fw ab12cd34", FirmwareStamp.identityLine(split))
    }

    // ── The rest of the line ─────────────────────────────────────────────

    @Test
    fun identityLine_namesBothBoardsWhenTheyDiffer() {
        val rec = record(ocBoard = "V10", fcBoard = "M2", fcFirmware = "ab12cd34+20261001-0900", seenAgoMs = 5_000)
        assertEquals("OC V10 / FC M2 · FC fw ab12cd34", FirmwareStamp.identityLine(rec))
        assertEquals(
            "Board v10",
            FirmwareStamp.identityLine(record(ocBoard = "v10", fcBoard = "V10", seenAgoMs = 5_000)),
            "board names compare case-insensitively",
        )
    }

    @Test
    fun identityLine_neverSaysWhenItWasLastSeen() {
        // That is the source line's to say, and only once the rocket is lost
        // (FleetDashboardTest): next to a live LoRa link it read as a rocket gone.
        for (rec in listOf(
            record(ocBoard = "v9", lastSeenAgoMs = 3 * 3_600_000L),
            record(ocBoard = "v9", seenAgoMs = 2 * day, lastSeenAgoMs = 2 * day),
            record(ocBoard = "v9"),
        )) {
            assertEquals("Board v9", FirmwareStamp.identityLine(rec))
        }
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
