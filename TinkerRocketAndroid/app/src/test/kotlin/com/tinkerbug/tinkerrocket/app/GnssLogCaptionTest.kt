package com.tinkerbug.tinkerrocket.app

import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * GNSS Logging's caption (user 2026-11-30): the receiver's IMU rate limit first
 * when it has one, then what Detailed and Reduced mean. Same text as iOS
 * `GnssLogCopy.caption`.
 */
class GnssLogCaptionTest {

    private val modes =
        "Detailed logs all of the receiver’s data. Reduced logs its raw measurements once a second."

    @Test fun theMosaicSaysDetailedLimitsTheRateFirst() {
        assertEquals("Detailed limits IMU logging to 4k. $modes", gnssLogModesCaption("mosaic-G5"))
    }

    @Test fun receiversThatAlwaysLimitTheRateSaySoFirst() {
        for (r in listOf("PX1105R", "gnss-sdr-dev")) {
            assertEquals(
                "This receiver limits IMU logging to 4k. $modes It logs the same either way.",
                gnssLogModesCaption(r),
            )
        }
    }

    @Test fun otherReceiversGetTheModesOnly() {
        assertEquals("$modes This receiver logs the same either way.", gnssLogModesCaption("u-blox"))
    }

    @Test fun anUnknownReceiverNamesTheMosaicLimit() {
        assertEquals("$modes On a mosaic-G5, Detailed limits IMU logging to 4k.", gnssLogModesCaption(null))
        assertEquals(gnssLogModesCaption(null), gnssLogModesCaption(""))
    }
}
