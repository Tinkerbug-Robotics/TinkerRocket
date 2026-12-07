package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.session.RocketProfile
import org.junit.Assert.assertEquals
import org.junit.Test

/**
 * GNSS Logging's caption (user 2026-11-30): for the mosaic-G5 and the
 * PX1105R / PX100, the selected setting's IMU limit first, then what Detailed
 * and Reduced mean. Same text as iOS `GnssLogCopy.caption`.
 */
class GnssLogCaptionTest {

    private val modes =
        "Detailed logs all of the receiver’s data. Reduced logs its raw measurements once a second."
    private val detailed = RocketProfile.GNSS_LOG_DETAILED
    private val reduced = RocketProfile.GNSS_LOG_REDUCED

    @Test fun theMosaicAndThePx100LeadWithTheSelectedSettingsLimit() {
        for (r in listOf("mosaic-G5", "PX1105R")) {
            assertEquals(r, "Detailed GNSS logging limits IMU logging rate to 4k. $modes", gnssLogModesCaption(r, detailed, true))
            assertEquals(r, "Reduced GNSS logging allows IMU logging rate up to 8k. $modes", gnssLogModesCaption(r, reduced, true))
            assertEquals(r, modes, gnssLogModesCaption(r, reduced, false))
        }
    }

    @Test fun theGnssBoardAlwaysLimitsTheRate() {
        for (s in listOf(detailed, reduced)) {
            assertEquals(
                "This receiver limits IMU logging rate to 4k. $modes It logs the same either way.",
                gnssLogModesCaption("gnss-sdr-dev", s, false),
            )
        }
    }

    @Test fun otherReceiversGetTheModesOnly() {
        assertEquals("$modes This receiver logs the same either way.", gnssLogModesCaption("u-blox", detailed, true))
    }

    @Test fun anUnknownReceiverNamesTheLimitedOnes() {
        assertEquals(
            "$modes With a mosaic-G5 or PX100, Detailed limits IMU logging rate to 4k.",
            gnssLogModesCaption(null, detailed, false),
        )
        assertEquals(gnssLogModesCaption(null, reduced, false), gnssLogModesCaption("", reduced, false))
    }

    @Test fun theSectionIsHiddenForAUblox() {
        assertEquals(false, gnssLogSectionShown("u-blox"))
        for (r in listOf("mosaic-G5", "PX1105R", "gnss-sdr-dev", "LC86G", "", null)) {
            assertEquals("$r", true, gnssLogSectionShown(r))
        }
    }

    /** User 2026-11-30: no fins, no fin clocking (the Beetle). Same text as iOS MountingCopy. */
    @Test fun mountingCaptionsDropFinClockingWithoutFins() {
        assertEquals("Set the board axis that points to the nose.", mountingCaption(manual = true, finControl = false))
        assertEquals("Finds the nose axis from gravity on the pad.", mountingCaption(manual = false, finControl = false))
        assertEquals(true, mountingCaption(manual = true, finControl = true).contains("fin clocking"))
        assertEquals(true, mountingCaption(manual = false, finControl = true).contains("fin clocking"))
    }
}
