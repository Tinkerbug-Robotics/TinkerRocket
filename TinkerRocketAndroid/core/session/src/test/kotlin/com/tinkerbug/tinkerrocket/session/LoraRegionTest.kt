package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import kotlin.random.Random
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * LoRa band by region, as the app runs it: the grid lookup, the channel rule,
 * the power helpers and the words. The expected regions and channel cases are
 * the firmware's own (tests_cpp/test_lora_region.cpp), so the app and the
 * boards cannot disagree about where a place is or which channel it allows.
 * The iOS twin is LoraRegionTests: same cases.
 */
class LoraRegionTest {

    private fun code(id: String): Int = LoraRegionTable.profiles.first { it.id == id }.code
    private fun profile(id: String): LoraRegionProfile = LoraRegionTable.profiles.first { it.id == id }

    // ── Grid ────────────────────────────────────────────────────────────

    @Test
    fun grid_decodesToAnLrg1Blob() {
        val g = LoraRegion.grid
        assertTrue(g.size > 16)
        assertEquals("LRG1", String(g, 0, 4, Charsets.US_ASCII))
        assertEquals(10, g[4].toInt() and 0xFF, "0.1 degree cells")
    }

    @Test
    fun lookup_knownCities() {
        val cases = listOf(
            Triple(40.85, -119.1, "US"),    // Black Rock
            Triple(32.99, -106.97, "US"),   // Spaceport America
            Triple(28.4, -80.6, "US"),      // Cape Canaveral
            Triple(21.3, -157.85, "US"),    // Honolulu
            Triple(18.45, -66.1, "US"),     // San Juan
            Triple(45.42, -75.7, "CA"),     // Ottawa
            Triple(19.43, -99.13, "MX"),    // Mexico City
            Triple(-23.55, -46.63, "BR"),   // Sao Paulo
            Triple(-34.6, -58.4, "AR"),     // Buenos Aires
            Triple(-33.45, -70.67, "CL"),   // Santiago
            Triple(-31.2, 136.8, "AU"),     // Woomera
            Triple(-36.85, 174.76, "NZ"),   // Auckland
            Triple(-43.95, -176.55, "NZ"),  // Chatham Islands
            Triple(52.52, 13.4, "EU"),      // Berlin
            Triple(28.3, -16.5, "EU"),      // Tenerife
            Triple(67.89, 21.1, "EU"),      // Esrange
            Triple(51.5, -0.12, "UK"),      // London
            Triple(55.75, 37.6, "RU"),      // Moscow
            Triple(32.08, 34.78, "IL"),     // Tel Aviv
            Triple(-26.2, 28.05, "ZA"),     // Johannesburg
            Triple(28.6, 77.2, "IN"),       // New Delhi
            Triple(39.9, 116.4, "CN"),      // Beijing
            Triple(30.4, 130.97, "JP"),     // Tanegashima
            Triple(37.57, 126.98, "KR"),    // Seoul
            Triple(25.03, 121.56, "TW"),    // Taipei
            Triple(22.32, 114.17, "HK"),    // Hong Kong
            Triple(1.35, 103.82, "SG"),     // Singapore
            Triple(3.14, 101.69, "MY"),     // Kuala Lumpur
            Triple(13.75, 100.5, "TH"),     // Bangkok
        )
        for ((lat, lon, id) in cases) {
            assertEquals(code(id), LoraRegion.lookup(lat, lon), "$id at $lat, $lon")
        }
    }

    @Test
    fun lookup_borderCells() {
        assertEquals(LoraRegion.BORDER, LoraRegion.lookup(31.76, -106.49), "El Paso")
        assertEquals(LoraRegion.BORDER, LoraRegion.lookup(46.2, 6.14), "Geneva")
        assertEquals(LoraRegion.BORDER, LoraRegion.lookup(-29.31, 27.48), "Maseru")
    }

    @Test
    fun lookup_noRegion() {
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(47.37, 8.54), "Zurich: not in the table")
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(59.9, 10.75), "Oslo")
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(30.0, -40.0), "mid-Atlantic")
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(5.16, -52.65), "Kourou")
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(Double.NaN, 0.0))
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(0.0, Double.NaN))
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(91.0, 0.0))
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(0.0, 181.0))
    }

    @Test
    fun lookup_wrapsAtTheDateLine() {
        assertEquals(LoraRegion.lookup(-16.5, -180.0), LoraRegion.lookup(-16.5, 180.0))
    }

    @Test
    fun lookup_isGarbageSafe() {
        val g = LoraRegion.grid
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(ByteArray(0), 52.52, 13.4))
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(g.copyOf(15), 52.52, 13.4))
        val badMagic = g.copyOf().also { it[0] = 'X'.code.toByte() }
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(badMagic, 52.52, 13.4))
        // Header and row offsets with no run data: every row points past the end.
        val rows = (g[6].toInt() and 0xFF) or ((g[7].toInt() and 0xFF) shl 8)
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(g.copyOf(16 + 4 * rows), 52.52, 13.4))
        // Header promising more rows than the blob holds.
        val tooManyRows = g.copyOf(64).also { it[6] = 0xFF.toByte(); it[7] = 0x7F }
        assertEquals(LoraRegion.NONE, LoraRegion.lookup(tooManyRows, 52.52, 13.4))
        // Zero K, rows or cols.
        for (i in listOf(4, 6, 8)) {
            val z = g.copyOf().also { it[i] = 0; if (i != 4) it[i + 1] = 0 }
            assertEquals(LoraRegion.NONE, LoraRegion.lookup(z, 52.52, 13.4), "zero at byte $i")
        }
        // Random bytes behind a valid magic never throw, and never answer out of range.
        val rnd = Random(1234)
        repeat(500) {
            val b = ByteArray(rnd.nextInt(16, 400)).also { rnd.nextBytes(it) }
            b[0] = 'L'.code.toByte(); b[1] = 'R'.code.toByte(); b[2] = 'G'.code.toByte(); b[3] = '1'.code.toByte()
            val r = LoraRegion.lookup(b, rnd.nextDouble(-90.0, 90.0), rnd.nextDouble(-180.0, 180.0))
            assertTrue(r in 0..255)
        }
        // A truncated real grid answers a region or none, never throws.
        val cut = g.copyOf(g.size / 2)
        LoraRegion.lookup(cut, -34.6, -58.4)
    }

    @Test
    fun phoneRegion_sendsABorderCellAsUnknown() {
        assertEquals(LoraRegion.NONE, LoraRegion.phoneRegion(31.76, -106.49))
        assertEquals(code("US"), LoraRegion.phoneRegion(40.85, -119.1))
        assertEquals(LoraRegion.NONE, LoraRegion.phoneRegion(47.37, 8.54))
    }

    // ── Table ───────────────────────────────────────────────────────────

    @Test
    fun names_andPickerList() {
        assertEquals("European Union", LoraRegion.name(code("EU")))
        assertNull(LoraRegion.name(0))
        assertNull(LoraRegion.name(255))
        assertNull(LoraRegion.name(LoraRegionTable.profiles.size + 1))
        val codes = LoraRegion.pickerCodes
        assertEquals(LoraRegion.NONE, codes.first(), "Automatic first")
        assertEquals(1 + LoraRegionTable.profiles.size, codes.size)
        assertEquals(23, LoraRegionTable.profiles.size)
        assertEquals("Automatic", LoraRegionText.optionName(0))
        assertEquals("United States", LoraRegionText.optionName(1))
        assertEquals("IREC", LoraRegionText.optionName(23))
    }

    @Test
    fun commandCode_sendsOnlyCodesTheTableKnows() {
        assertEquals(0, LoraRegion.commandCode(0))
        assertEquals(9, LoraRegion.commandCode(9))
        assertEquals(22, LoraRegion.commandCode(22))
        assertEquals(23, LoraRegion.commandCode(23))
        assertEquals(0, LoraRegion.commandCode(24))
        assertEquals(0, LoraRegion.commandCode(255))
        assertEquals(0, LoraRegion.commandCode(-1))
    }

    // ── Channels (tests_cpp/test_lora_region.cpp) ───────────────────────

    @Test
    fun channelAllowed_matchesTheFirmware() {
        fun ok(id: String, f: Double, bw: Double) = LoraRegion.channelAllowed(profile(id), f, bw)
        assertTrue(ok("EU", 869.525, 250.0))
        assertTrue(ok("EU", 869.525, 125.0))
        assertFalse(ok("EU", 869.55, 250.0), "spills past 869.65")
        assertFalse(ok("EU", 869.525, 500.0), "wider than EU allows")
        assertFalse(ok("EU", 915.0, 250.0))

        // IREC: one 500 kHz channel, whole inside one of its three ranges.
        for (i in 0..14) assertTrue(ok("IC", 913.4 + 0.8 * i, 500.0), "COTS GPS channel $i")
        assertTrue(ok("IC", 912.6, 500.0), "the Pit channel")
        assertTrue(ok("IC", 902.25, 500.0))
        assertTrue(ok("IC", 911.75, 500.0))
        for (f in listOf(912.0, 913.0, 925.0, 925.6, 926.8)) assertFalse(ok("IC", f, 500.0), "$f")
        assertFalse(ok("IC", 918.2, 250.0), "narrower than IREC allows")
        assertFalse(ok("IC", 918.2, 125.0))

        assertTrue(ok("JP", 922.5, 250.0))
        assertTrue(ok("JP", 927.9, 250.0))
        assertFalse(ok("JP", 922.6, 250.0), "off the 200 kHz grid")
        assertFalse(ok("JP", 922.3, 250.0), "spills below 922.3")
        assertFalse(ok("JP", 928.1, 250.0))

        assertTrue(ok("KR", 922.1, 250.0))
        assertTrue(ok("KR", 922.5, 250.0))
        assertTrue(ok("KR", 923.3, 250.0))
        assertFalse(ok("KR", 921.9, 250.0))
        assertFalse(ok("KR", 922.4, 250.0))

        assertTrue(ok("IL", 916.0, 125.0))
        assertFalse(ok("IL", 916.0, 250.0))
        assertTrue(ok("IN", 866.5, 125.0))
        assertFalse(ok("IN", 866.5, 250.0))

        assertTrue(ok("BR", 905.0, 250.0))
        assertFalse(ok("BR", 910.0, 250.0), "in the gap between Brazil's two bands")
        assertTrue(ok("BR", 915.125, 250.0))
        assertFalse(ok("BR", 915.0, 250.0))

        assertTrue(ok("HK", 919.75, 250.0))
        assertFalse(ok("HK", 922.5, 250.0), "922.5 is in Hong Kong's hopping band only")

        assertFalse(LoraRegion.channelAllowed(null, 915.0, 250.0))
        val au = profile("AU")
        assertFalse(LoraRegion.channelAllowed(au, Double.NaN, 250.0))
        assertFalse(LoraRegion.channelAllowed(au, 922.5, Double.NaN))
        assertFalse(LoraRegion.channelAllowed(au, 0.0, 250.0))
        assertFalse(LoraRegion.channelAllowed(au, 922.5, 0.0))
        assertFalse(LoraRegion.channelAllowed(au, -922.5, 250.0))
        assertFalse(LoraRegion.channelAllowed(au, Double.POSITIVE_INFINITY, 250.0))
        assertFalse(LoraRegion.channelAllowed(au, 922.5, Double.POSITIVE_INFINITY))
        assertFalse(LoraRegion.channelAllowed(0, 915f, 250f), "no region")
    }

    // ── Power ───────────────────────────────────────────────────────────

    @Test
    fun limit_followsTheLinkMode() {
        assertEquals(-4, LoraRegion.limitDbm(profile("US"), hopping = false))
        assertEquals(30, LoraRegion.limitDbm(profile("US"), hopping = true))
        assertEquals(24, LoraRegion.limitDbm(profile("CL"), hopping = true), "no hopping profile: fixed figure")
        assertNull(LoraRegion.limitDbm(null, hopping = false))
        assertTrue(LoraRegion.hoppingRaisesLimit(profile("US"), hopping = false))
        assertFalse(LoraRegion.hoppingRaisesLimit(profile("US"), hopping = true))
        assertFalse(LoraRegion.hoppingRaisesLimit(profile("EU"), hopping = false))
    }

    @Test
    fun powerAboveLimit_trustsTheDeviceForThePowerItReports() {
        // The pick is the power in use: the device's "lra" decides.
        assertTrue(LoraRegion.powerAboveLimit(17, 17, reportedAbove = true, limitDbm = 20))
        assertFalse(LoraRegion.powerAboveLimit(17, 17, reportedAbove = false, limitDbm = -4))
        // A pick not sent yet is compared here.
        assertTrue(LoraRegion.powerAboveLimit(17, 10, reportedAbove = false, limitDbm = 13))
        assertFalse(LoraRegion.powerAboveLimit(10, 17, reportedAbove = true, limitDbm = 13))
        assertFalse(LoraRegion.powerAboveLimit(13, null, reportedAbove = null, limitDbm = 13), "at the limit")
    }

    /**
     * Decided 2026-12-11: hopping starts at the most the region allows for
     * hopping, within this radio's range; Fixed Channel at the one-channel
     * figure. Firmware: LoraHopPower.StartsAtTheMostEachHoppingRegionAllows.
     */
    @Test
    fun startPower_followsTheLinkMode() {
        for (id in listOf("US", "CA", "BR", "TW")) {
            assertEquals(-4, LoraRegion.startDbm(profile(id), hopping = false), id)
            assertEquals(22, LoraRegion.startDbm(profile(id), hopping = true), id)
        }
        assertEquals(10, LoraRegion.startDbm(profile("HK"), hopping = false))
        assertEquals(22, LoraRegion.startDbm(profile("HK"), hopping = true))
        assertEquals(-9, LoraRegion.startDbm(profile("MX"), hopping = false), "this radio's lowest setting")
        assertEquals(22, LoraRegion.startDbm(profile("CL"), hopping = true), "no hopping profile: the fixed figure")
        for (p in LoraRegionTable.profiles.filter { it.hopBands.isNotEmpty() }) {
            assertEquals(minOf(p.hopLimitDbm, LoraRegionTable.MODULE_MAX_DBM), LoraRegion.startDbm(p, hopping = true), p.id)
        }
    }

    /** The control shows the power of the link mode on screen; firmware without the hopping power hops at "lpw". */
    @Test
    fun reportedPower_followsTheLinkMode() {
        assertEquals(22, LoraRegion.reportedPowerDbm(-4, 22, hopping = true))
        assertEquals(-4, LoraRegion.reportedPowerDbm(-4, 22, hopping = false))
        assertEquals(12, LoraRegion.reportedPowerDbm(12, null, hopping = true))
        assertNull(LoraRegion.reportedPowerDbm(null, null, hopping = true))
    }

    // ── Words ───────────────────────────────────────────────────────────

    @Test
    fun text_aboveLimit() {
        assertEquals(
            "This is above the United States limit of -4 dBm. Lower the power to -4 dBm or less, " +
                "or switch Link Mode to Frequency Hopping.",
            LoraRegionText.aboveLimit("United States", -4, hopHelps = true),
        )
        assertEquals(
            "This is above the European Union limit of 26 dBm. Lower the power to 26 dBm or less.",
            LoraRegionText.aboveLimit("European Union", 26, hopHelps = false),
        )
        assertEquals(
            "The Mexico limit is -52 dBm, below this radio’s lowest setting of -9 dBm. " +
                "Switch Link Mode to Frequency Hopping to get under it.",
            LoraRegionText.aboveLimit("Mexico", -52, hopHelps = true),
        )
        assertEquals(
            "The Mexico limit is -52 dBm, below this radio’s lowest setting of -9 dBm.",
            LoraRegionText.aboveLimit("Mexico", -52, hopHelps = false),
        )
    }

    @Test
    fun text_rowsAndNotices() {
        assertEquals("Automatic", LoraRegionText.optionName(0))
        assertEquals("Japan", LoraRegionText.optionName(code("JP")))
        assertEquals(
            "Automatic picks the region by location. The limits are those of the region in use.",
            LoraRegionText.FOOTER,
        )
        assertEquals(LoraRegion.Source.PHONE, LoraRegion.Source.fromWire(2))
        assertNull(LoraRegion.Source.fromWire(5))
        assertNull(LoraRegion.Source.fromWire(null))
        assertEquals("42 s of 360 s this hour", LoraRegionText.airtimeText(usedMs = 42_500, dutyPermille = 100))
        assertEquals(
            "LoRa transmit is off until a region is set. Wait for the rocket’s GNSS fix, allow location " +
                "for this app, or pick a region.",
            LoraRegionText.TRANSMITTER_OFF,
        )
    }

    @Test
    fun text_padRate() {
        assertEquals("10%", LoraRegionText.percentText(100))
        assertEquals("2.5%", LoraRegionText.percentText(25))
        assertEquals("1%", LoraRegionText.percentText(10))
        assertEquals(
            "Automatic spaces pad frames to fit the European Union limit of 10% airtime per hour and keeps a " +
                "share for the flight. In flight the rocket always sends every frame, and after landing at least " +
                "one every 10 s.",
            LoraRegionText.padRateNote(full = false, region = code("EU"), dutyPermille = 100),
        )
        assertEquals(
            "Full rate ignores the India limit of 2.5% airtime per hour on the pad. " +
                "Turn it off to space pad frames by the limit.",
            LoraRegionText.padRateNote(full = true, region = code("IN"), dutyPermille = 25),
        )
        assertEquals(LoraRegionText.PAD_RATE_NO_LIMIT, LoraRegionText.padRateNote(true, code("US"), 0))
        assertEquals(LoraRegionText.PAD_RATE_NO_LIMIT, LoraRegionText.padRateNote(true, 0, 0))
    }

    @Test
    fun text_power() {
        assertEquals(
            "Rockets and the base station hop at 22 dBm, this radio’s maximum, from every power-on.",
            LoraRegionText.powerStart("United States", hopping = true, startDbm = 22, limitDbm = 30),
        )
        assertEquals(
            "Rockets and the base station hop at 22 dBm, the Argentina hopping limit, from every power-on.",
            LoraRegionText.powerStart("Argentina", hopping = true, startDbm = 22, limitDbm = 22),
        )
        assertEquals(
            "Every power-on starts at -4 dBm, the United States one-channel limit.",
            LoraRegionText.powerStart("United States", hopping = false, startDbm = -4, limitDbm = -4),
        )
        assertEquals(
            "Every power-on starts at -9 dBm, this radio’s lowest setting.",
            LoraRegionText.powerStart("Mexico", hopping = false, startDbm = -9, limitDbm = -52),
        )
        assertEquals(
            "Every power-on starts at 22 dBm, this radio’s maximum.",
            LoraRegionText.powerStart("Australia", hopping = false, startDbm = 22, limitDbm = 27),
        )
        assertEquals(
            "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel stays at or under -4 dBm.",
            LoraRegionText.powerHopping(-4),
        )
        assertEquals(
            "A change goes to the base station and every rocket it hears, and lasts until each powers off or the region changes.",
            LoraRegionText.POWER_HOP_CHANGE,
        )
        assertEquals(
            "Sets transmit power on the base station and rocket. Rolls back if the rocket can't be reached.",
            LoraRegionText.POWER_FIXED,
        )
        assertEquals(
            "Update this base station’s firmware to change power while hopping.",
            LoraRegionText.POWER_HOPPING_NEEDS_UPDATE,
        )
    }

    /**
     * #2025: Mexico and Argentina's one-channel limits sit under this radio's
     * lowest setting, so hopping there warns about what still goes on one
     * channel. Only while hopping, and only there. iOS: the same words.
     */
    @Test
    fun oneChannelAboveLimit_onlyWhileHoppingInMexicoAndArgentina() {
        for (id in listOf("MX", "AR")) {
            val p = LoraRegion.profile(code(id))!!
            assertTrue(LoraRegion.oneChannelAboveLimit(p, hopping = true), id)
            assertFalse(LoraRegion.oneChannelAboveLimit(p, hopping = false), id)
        }
        for (id in listOf("US", "CA", "BR", "TW", "HK", "AU", "EU", "JP")) {
            val p = LoraRegion.profile(code(id))!!
            assertFalse(LoraRegion.oneChannelAboveLimit(p, hopping = true), id)
        }
        val mx = LoraRegion.profile(code("MX"))!!
        assertEquals(
            "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel goes out at -9 dBm, this radio\u2019s lowest setting. That is above the Mexico one-channel limit of -52 dBm.",
            LoraRegionText.oneChannelAboveLimit(mx.name, LoraRegion.startDbm(mx, hopping = false), mx.fixedLimitDbm),
        )
        val ar = LoraRegion.profile(code("AR"))!!
        assertEquals(
            "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel goes out at -9 dBm, this radio\u2019s lowest setting. That is above the Argentina one-channel limit of -10 dBm.",
            LoraRegionText.oneChannelAboveLimit(ar.name, LoraRegion.startDbm(ar, hopping = false), ar.fixedLimitDbm),
        )
    }

    /**
     * The limits the section lists for the region in use (user 2026-12-27: in
     * place of which fix or phone set the region). iOS twin: testTextLimits.
     */
    @Test
    fun text_limits() {
        fun lines(id: String, duty: Int? = null): List<String> =
            LoraRegionText.limits(LoraRegion.profile(code(id))!!, duty).map { "${it.label}: ${it.value}" }
        // One channel and hopping have a power limit each.
        assertEquals(
            listOf(
                "Band: 902–928 MHz", "Bandwidth: Up to 500 kHz",
                "Power, one channel: Up to -4 dBm", "Power, hopping: Up to 22 dBm",
            ),
            lines("US"),
        )
        // Hopping needs a narrower bandwidth there (#2021).
        assertEquals(
            listOf(
                "Band: 915–928 MHz",
                "Bandwidth, one channel: Up to 500 kHz", "Bandwidth, hopping: Up to 125 kHz",
                "Power, one channel: Up to -10 dBm", "Power, hopping: Up to 22 dBm",
            ),
            lines("AR"),
        )
        // Two bands.
        assertEquals("Band: 902–907.5, 915–928 MHz", lines("BR").first())
        // One channel in one band, hopping in another.
        assertEquals(
            listOf("Band, one channel: 919.5–920 MHz", "Band, hopping: 920–925 MHz"),
            lines("HK").take(2),
        )
        // A region that never hops has one line each. An airtime limit.
        assertEquals(
            listOf(
                "Band: 869.4–869.65 MHz", "Bandwidth: Up to 250 kHz",
                "Power: Up to 22 dBm", "Airtime: Up to 10% of each hour",
            ),
            lines("EU"),
        )
        // IREC: three ranges, one bandwidth, never hopping.
        assertEquals(
            listOf("Band: 902–912, 912–913, 913–925 MHz", "Bandwidth: 500 kHz", "Power: Up to 22 dBm"),
            lines("IC"),
        )
        assertEquals(LoraRegion.HopUnavailable.Region, LoraRegion.hopUnavailable(profile("IC"), 500.0))
        // A channel grid, a longest send, and listening first.
        assertEquals(
            listOf(
                "Band: 922.3–928.1 MHz", "Bandwidth: Up to 250 kHz",
                "Channels: Every 200 kHz from 922.5 MHz", "Power: Up to 13 dBm",
                "Airtime: Up to 10% of each hour", "Longest send: 200 ms",
                "Listen before talk: Required",
            ),
            lines("JP"),
        )
        assertEquals(listOf("Longest send: 4 s", "Listen before talk: Required"), lines("KR").takeLast(2))
        // The board's own airtime figure ("lrd") goes before the table's.
        assertEquals("Airtime: Up to 2.5% of each hour", lines("EU", duty = 25).last())
        assertEquals("Power: Up to 22 dBm", lines("EU", duty = 0).last(), "a board that applies no airtime limit")
        assertEquals("Airtime: Up to 10% of each hour", lines("US", duty = 100).last())

        // Every region: a band, a bandwidth and a power, and no line twice.
        for (p in LoraRegionTable.profiles) {
            val labels = LoraRegionText.limits(p).map { it.label }
            assertEquals(labels.toSet().size, labels.size, "${p.id}: $labels")
            for (start in listOf(LoraRegionText.ROW_BAND, LoraRegionText.ROW_BANDWIDTH, LoraRegionText.ROW_POWER)) {
                assertTrue(labels.any { it == start || it.startsWith("$start, ") }, "${p.id} has no $start")
            }
            // A line for hopping where its figure, as shown, is another.
            val cap = LoraRegionTable.MODULE_MAX_DBM
            assertEquals(
                LoraRegion.hopBandwidthKHz(p) != null && minOf(p.hopLimitDbm, cap) != minOf(p.fixedLimitDbm, cap),
                "Power, hopping" in labels, p.id,
            )
            // No power above the radio's own maximum (user 2026-12-27).
            for (row in LoraRegionText.limits(p).filter { it.label.startsWith(LoraRegionText.ROW_POWER) }) {
                val shown = row.value.removePrefix("Up to ").removeSuffix(" dBm").toIntOrNull()
                assertTrue(shown != null && shown <= cap, "${p.id}: ${row.value}")
            }
        }
        assertTrue(
            LoraRegion.profile(code("US"))!!.hopLimitDbm > LoraRegionTable.MODULE_MAX_DBM,
            "the case this guards: a region that allows more than the radio sends",
        )
        assertEquals("1500 ms", LoraRegionText.durationText(1500))
    }

    /**
     * The base station's Channel group: the figures of the link mode beside
     * them, and the power in its own group. iOS testTextLimits.
     */
    @Test
    fun text_limitsOfOneLinkMode() {
        fun channel(id: String, hopping: Boolean) =
            LoraRegionText.limits(profile(id), hopping = hopping).map { "${it.label}: ${it.value}" }
        assertEquals("Band: 919.5–920 MHz", channel("HK", hopping = false).first())
        assertEquals("Band: 920–925 MHz", channel("HK", hopping = true).first())
        assertEquals(listOf("Band: 915–928 MHz", "Bandwidth: Up to 125 kHz"), channel("AR", hopping = true))
        assertEquals(
            listOf("Band: 869.4–869.65 MHz", "Bandwidth: Up to 250 kHz", "Airtime: Up to 10% of each hour"),
            channel("EU", hopping = false),
        )
        assertEquals("-4 dBm", LoraRegionText.regionLimit(profile("US"), hopping = false))
        assertEquals("22 dBm", LoraRegionText.regionLimit(profile("US"), hopping = true), "what the radio can send")
    }

    /** IREC: the channel a board starts on, and how to go back to the region's own. */
    @Test
    fun text_startsOn() {
        val ic = profile("IC")
        assertEquals(listOf("IC"), LoraRegionTable.profiles.filter { it.keepsChannel }.map { it.id })
        assertEquals("912.6 MHz", LoraRegionText.startsOn(ic, null))
        assertEquals("918.2 MHz", LoraRegionText.startsOn(ic, 918.2))
        assertEquals(
            "Change the frequency in the base station’s settings. Once it hears the rocket there, both start on " +
                "that channel.",
            LoraRegionText.startsOnNote(ic, null),
        )
        assertEquals(
            "This board keeps its channel when it is switched off. To go back to 912.6 MHz, pick Automatic, then IREC.",
            LoraRegionText.startsOnNote(ic, 918.2),
        )
    }

    /** The feature reports figures and how to stay within them; it makes no regulatory claims. */
    @Test
    fun text_makesNoComplianceClaims() {
        val all = buildList {
            add(LoraRegionText.FOOTER); add(LoraRegionText.TRANSMITTER_OFF)
            LoraRegionTable.profiles.forEach { p -> LoraRegionText.limits(p).forEach { add(it.label); add(it.value) } }
            add(LoraRegionText.aboveLimit("X", -52, true)); add(LoraRegionText.aboveLimit("X", 10, true))
            add(LoraRegionText.scanBandNote("250", "X")); add(LoraRegionText.scanNoChoice("X", 869.4, 869.65))
            add(LoraRegionText.PAD_RATE_LABEL); add(LoraRegionText.PAD_RATE_NO_LIMIT)
            add(LoraRegionText.padRateAutomatic("X", 100)); add(LoraRegionText.padRateFull("X", 100))
            for ((hop, start, limit) in listOf(
                Triple(true, 22, 30), Triple(true, 22, 22), Triple(true, -9, -52),
                Triple(false, -4, -4), Triple(false, 22, 27), Triple(false, -9, -52),
            )) add(LoraRegionText.powerStart("X", hop, start, limit))
            add(LoraRegionText.powerHopping(-4)); add(LoraRegionText.POWER_HOP_CHANGE)
            add(LoraRegionText.POWER_FIXED); add(LoraRegionText.POWER_HOPPING_NEEDS_UPDATE)
            add(LoraRegionText.oneChannelAboveLimit("X", -9, -52))
        }
        val banned = listOf("legal", "compliant", "compliance", "certified", "fcc", "regulat", "permitted", "law")
        for (s in all) for (w in banned) assertFalse(s.lowercase().contains(w), "\"$w\" in: $s")
    }

    // ── Frequency Scan with a region ────────────────────────────────────

    private fun scan(start: Float, stepKHz: Float, n: Int, rssi: (Int) -> Int = { -100 }) =
        (0 until n).map { FrequencyScanSample(start + stepKHz * it / 1000f, rssi(it)) }

    @Test
    fun scanPick_offersOnlyTheRegionsChannels() {
        // EU at BW250: one channel fits 869.4–869.65.
        val eu = scan(869.4f, 25f, 11)
        val offer = ScanChannelPick.choices(eu, 250f, code("EU"))
        assertEquals(1, offer.size)
        assertTrue(abs(offer[0].freqMhz - 869.525f) < 0.001f)
        // Japan: on the 200 kHz grid only.
        val jp = scan(922.3f, 100f, 59)
        val jpOffer = ScanChannelPick.choices(jp, 250f, code("JP"))
        assertTrue(jpOffer.isNotEmpty())
        assertTrue(jpOffer.all { LoraRegion.channelAllowed(code("JP"), it.freqMhz, 250f) })
        assertFalse(jpOffer.any { abs(it.freqMhz - 922.6f) < 0.001f })
        // The recommendation and the resolve come from the same offer.
        val rec = ScanChannelPick.recommended(jp, 250f, code("JP"))
        assertTrue(rec != null && rec in jpOffer)
        assertEquals(rec, ScanChannelPick.resolve(922.6f, jp, 250f, code("JP")), "an off-grid pick falls back")
    }

    @Test
    fun scanPick_noRegionKeepsThe902To928Rule() {
        val us = scan(902f, 500f, 53)
        assertEquals(ScanChannelPick.choices(us, 250f), ScanChannelPick.choices(us, 250f, 0))
        assertEquals(51, ScanChannelPick.choices(us, 250f, 0).size)
        assertTrue(ScanChannelPick.fitsBand(915f, 250f, 0))
        assertFalse(ScanChannelPick.fitsBand(902f, 250f, 0))
        // US with a region: the same band, so the same channels.
        assertEquals(ScanChannelPick.choices(us, 250f), ScanChannelPick.choices(us, 250f, code("US")))
    }

    @Test
    fun scanPick_words() {
        assertEquals(
            "Only channels whose full 250 kHz bandwidth fits the European Union bands are listed.",
            ScanChannelPick.bandNote(250f, code("EU")),
        )
        assertEquals(ScanChannelPick.bandNote(250f), ScanChannelPick.bandNote(250f, 0))
        assertEquals(
            "No channel in this scan fits the European Union bands at the current bandwidth. Scan 869.4–869.65 MHz.",
            ScanChannelPick.noChoice(code("EU")),
        )
        assertEquals(
            "No channel in this scan fits the Brazil bands at the current bandwidth. Scan 902–928 MHz.",
            ScanChannelPick.noChoice(code("BR")),
        )
        assertEquals(ScanChannelPick.NO_CHOICE, ScanChannelPick.noChoice(0))
    }

    private fun abs(f: Float) = kotlin.math.abs(f)

    // Hopping availability (#2021, #2024): the same counts as the firmware.
    @Test
    fun hopChannelCount_matchesTheFirmware() {
        val want = mapOf(
            "US" to listOf(139, 69, 35), "CA" to listOf(139, 69, 35), "MX" to listOf(139, 69, 35),
            "BR" to listOf(98, 50, 24), "AR" to listOf(69, 35, 17),
            "TW" to listOf(27, 13, 7), "HK" to listOf(27, 13, 7),
        )
        for ((id, counts) in want) {
            listOf(125.0, 250.0, 500.0).zip(counts).forEach { (bw, n) ->
                assertEquals(n, LoraRegion.hopChannelCount(profile(id), bw), "$id BW$bw")
            }
        }
        assertEquals(0, LoraRegion.hopChannelCount(profile("EU"), 250.0))
    }

    @Test
    fun whichBandwidthHops() {
        assertEquals(500, LoraRegion.hopBandwidthKHz(profile("US")))
        assertEquals(250, LoraRegion.hopBandwidthKHz(profile("BR")))
        assertEquals(125, LoraRegion.hopBandwidthKHz(profile("AR")))
        assertEquals(250, LoraRegion.hopBandwidthKHz(profile("TW")))
        assertEquals(250, LoraRegion.hopBandwidthKHz(profile("HK")))
        assertEquals(null, LoraRegion.hopBandwidthKHz(profile("EU")))
        assertEquals(125, LoraRegion.hopBandwidthNeeded(profile("AR"), 250.0))
        assertEquals(null, LoraRegion.hopBandwidthNeeded(profile("AR"), 125.0))
        assertEquals(250, LoraRegion.hopBandwidthNeeded(profile("TW"), 500.0))
    }

    @Test
    fun whyHoppingIsUnavailable() {
        assertEquals(LoraRegion.HopUnavailable.Region, LoraRegion.hopUnavailable(profile("EU"), 250.0))
        assertEquals(LoraRegion.HopUnavailable.Bandwidth(125), LoraRegion.hopUnavailable(profile("AR"), 250.0))
        assertEquals(LoraRegion.HopUnavailable.Modulation, LoraRegion.hopUnavailable(profile("US"), 250.0))
        assertEquals("Frequency hopping isn’t available in European Union.",
            LoraRegionText.hopUnavailable(LoraRegion.HopUnavailable.Region, "European Union"))
        assertEquals("Set the bandwidth to 125 kHz to use frequency hopping.",
            LoraRegionText.hopUnavailable(LoraRegion.HopUnavailable.Bandwidth(125), "Argentina"))
        assertEquals("Lower the spreading factor to use frequency hopping.",
            LoraRegionText.hopUnavailable(LoraRegion.HopUnavailable.Modulation, "United States"))
    }

    @Test
    fun argentinaAtTwoFiftyIsToldTheBandwidth() {
        assertTrue(LoraRegion.hoppingRaisesLimit(profile("AR"), false, 250.0))
        assertFalse(LoraRegion.hoppingRaisesLimit(profile("EU"), false, 250.0))
        assertEquals(
            "The Argentina limit is -10 dBm, below this radio’s lowest setting of -9 dBm. Set the bandwidth " +
                "to 125 kHz and switch Link Mode to Frequency Hopping to get under it.",
            LoraRegionText.aboveLimit("Argentina", -10, hopHelps = true, hopBandwidthKHz = 125),
        )
        assertEquals(
            "This is above the Argentina limit of 10 dBm. Lower the power to 10 dBm or less, or set the " +
                "bandwidth to 125 kHz and switch Link Mode to Frequency Hopping.",
            LoraRegionText.aboveLimit("Argentina", 10, hopHelps = true, hopBandwidthKHz = 125),
        )
    }

    @Test
    fun heldAndDifferingRegionText() {
        assertEquals("LoRa transmit is off: Japan requires listen before talk, which this board can’t do.",
            LoraRegionText.transmitHeld(1, "Japan"))
        assertEquals("LoRa transmit is off: frames are too long for Japan. Lower the spreading factor or " +
            "widen the bandwidth.", LoraRegionText.transmitHeld(2, "Japan"))
        assertEquals(null, LoraRegionText.transmitHeld(0, "Japan"))
        assertEquals("A rocket uses Canada. Use one region for the base station and every rocket.",
            LoraRegionText.rocketRegionDiffers("Canada"))
    }

    @Test
    fun phoneRegionNeedsARecentFix() {
        assertTrue(LoraRegion.phoneFixUsable(30.0, 5.0))
        assertTrue(LoraRegion.phoneFixUsable(5_000.0, 300.0))
        assertFalse(LoraRegion.phoneFixUsable(20_000.0, 5.0))
        assertFalse(LoraRegion.phoneFixUsable(30.0, 3_600.0))
        assertFalse(LoraRegion.phoneFixUsable(null, 5.0))
        assertFalse(LoraRegion.phoneFixUsable(30.0, null))
    }
}
