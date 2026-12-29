package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Which channels a Frequency Scan may offer for a Fixed Channel move, which
 * one is recommended, and the words the screen and the confirm use.
 *
 * The iOS twin is `ScanChannelPickTests.swift`; the cases and expected strings
 * are the same on purpose, so the two apps cannot drift. The refusal rules
 * (base station, connected, readback, rocket heard in 10 s) are
 * [LoraAutoApplyTest]; the send path is in [DeviceSessionTest].
 */
class ScanChannelPickTest {

    private val eps = 1e-4f

    /** A scan the way the base station reports one: start + step·i in Float. */
    private fun scan(start: Float = 902.0f, stepKHz: Float = 500.0f, rssi: List<Int>) =
        rssi.mapIndexed { i, r -> FrequencyScanSample(start + (stepKHz * i) / 1000.0f, r) }

    /** The default 902–928 MHz, 500 kHz scan: 53 samples at −100 dBm except overrides. */
    private fun fullBand(overrides: Map<Int, Int> = emptyMap()) =
        scan(rssi = (0 until 53).map { overrides[it] ?: -100 })

    // ── Band edges ──────────────────────────────────────────────────────

    @Test
    fun `centre range keeps the whole bandwidth inside 902-928`() {
        val r250 = assertNotNull(ScanChannelPick.centerRange(250f))
        assertEquals(902.125, r250.start, 1e-9)
        assertEquals(927.875, r250.endInclusive, 1e-9)
        val r125 = assertNotNull(ScanChannelPick.centerRange(125f))
        assertEquals(902.0625, r125.start, 1e-9)
        assertEquals(927.9375, r125.endInclusive, 1e-9)
        val r500 = assertNotNull(ScanChannelPick.centerRange(500f))
        assertEquals(902.25, r500.start, 1e-9)
        assertEquals(927.75, r500.endInclusive, 1e-9)
    }

    @Test
    fun `an unknown or impossible bandwidth offers nothing`() {
        assertNull(ScanChannelPick.centerRange(0f))
        assertNull(ScanChannelPick.centerRange(-250f))
        assertNull(ScanChannelPick.centerRange(Float.NaN))
        assertNull(ScanChannelPick.centerRange(30_000f)) // wider than the band
    }

    @Test
    fun `fits band at bw250`() {
        assertFalse(ScanChannelPick.fitsBand(902.0f, 250f)) // half below 902
        assertTrue(ScanChannelPick.fitsBand(902.125f, 250f)) // edge exactly
        assertTrue(ScanChannelPick.fitsBand(915.0f, 250f))
        assertTrue(ScanChannelPick.fitsBand(927.875f, 250f))
        assertFalse(ScanChannelPick.fitsBand(927.9f, 250f))
        assertFalse(ScanChannelPick.fitsBand(928.0f, 250f))
        assertFalse(ScanChannelPick.fitsBand(930.0f, 250f))
        assertFalse(ScanChannelPick.fitsBand(Float.NaN, 250f))
    }

    @Test
    fun `the edge holds for a frequency built in float`() {
        // 902.0 + 125·1/1000 computed in Float, as the scan frame does.
        val edge = scan(start = 902.0f, stepKHz = 125f, rssi = listOf(-100, -100))[1].freqMhz
        assertTrue(ScanChannelPick.fitsBand(edge, 250f))
    }

    // ── Choices and recommendation ──────────────────────────────────────

    @Test
    fun `default scan offers 51 channels at bw250`() {
        // 902.0 and 928.0 would spill outside the band; 902.5 … 927.5 fit.
        val offer = ScanChannelPick.choices(fullBand(), 250f)
        assertEquals(51, offer.size)
        assertEquals(902.5f, offer.first().freqMhz, eps)
        assertEquals(927.5f, offer.last().freqMhz, eps)
    }

    @Test
    fun `bw500 drops the same two edges at a 500 kHz step`() {
        assertEquals(51, ScanChannelPick.choices(fullBand(), 500f).size)
    }

    @Test
    fun `recommended is the quietest channel on offer, not the quietest sample`() {
        // 902.0 (index 0) is the quietest sample but cannot be offered at BW250.
        val rec = ScanChannelPick.recommended(fullBand(mapOf(0 to -130, 26 to -120)), 250f)
        assertEquals(915.0f, assertNotNull(rec).freqMhz, eps)
    }

    @Test
    fun `a tie goes to the lower frequency`() {
        val rec = ScanChannelPick.recommended(fullBand(mapOf(40 to -125, 10 to -125)), 250f)
        assertEquals(907.0f, assertNotNull(rec).freqMhz, eps)
    }

    @Test
    fun `a scan with nothing in band recommends nothing`() {
        val outside = scan(start = 940.0f, stepKHz = 500f, rssi = listOf(-120, -110))
        assertTrue(ScanChannelPick.choices(outside, 250f).isEmpty())
        assertNull(ScanChannelPick.recommended(outside, 250f))
        assertNull(ScanChannelPick.resolve(940.0f, outside, 250f))
    }

    // ── The user's pick ─────────────────────────────────────────────────

    @Test
    fun `no pick means the recommendation is preselected`() {
        val r = ScanChannelPick.resolve(null, fullBand(mapOf(26 to -120)), 250f)
        assertEquals(915.0f, assertNotNull(r).freqMhz, eps)
    }

    @Test
    fun `a pick on offer wins over the recommendation`() {
        val r = ScanChannelPick.resolve(920.5f, fullBand(mapOf(26 to -120)), 250f)
        assertEquals(920.5f, assertNotNull(r).freqMhz, eps)
    }

    @Test
    fun `a pick that is not on offer falls back to the recommendation`() {
        val samples = fullBand(mapOf(26 to -120))
        // Out of band at BW250, and a frequency this scan never sampled.
        for (stale in listOf(902.0f, 916.3f)) {
            val r = ScanChannelPick.resolve(stale, samples, 250f)
            assertEquals(915.0f, assertNotNull(r).freqMhz, eps, "$stale")
        }
    }

    @Test
    fun `tapping the chart picks the nearest channel on offer`() {
        val offer = ScanChannelPick.choices(fullBand(), 250f)
        assertEquals(915.0f, assertNotNull(ScanChannelPick.nearest(915.2, offer)).freqMhz, eps)
        assertEquals(915.5f, assertNotNull(ScanChannelPick.nearest(915.3, offer)).freqMhz, eps)
        // A tap on the grey 902.0 bar lands on the first channel that fits.
        assertEquals(902.5f, assertNotNull(ScanChannelPick.nearest(902.0, offer)).freqMhz, eps)
        assertNull(ScanChannelPick.nearest(915.0, emptyList()))
    }

    @Test
    fun `same channel within a kilohertz`() {
        assertTrue(ScanChannelPick.sameChannel(915.0f, 915.0f))
        assertTrue(ScanChannelPick.sameChannel(915.0f, 915.0004f))
        assertFalse(ScanChannelPick.sameChannel(915.0f, 915.002f))
        assertFalse(ScanChannelPick.sameChannel(915.0f, null))
    }

    // ── Words (iOS asserts the same strings) ────────────────────────────

    @Test
    fun `frequency text uses a third decimal only when needed`() {
        assertEquals("915.00", ScanChannelPick.mhzText(915.0f))
        assertEquals("902.50", ScanChannelPick.mhzText(902.5f))
        assertEquals("902.125", ScanChannelPick.mhzText(902.125f))
        assertEquals("902.30", ScanChannelPick.mhzText(902.3f)) // not exact in Float
    }

    @Test
    fun `row text`() {
        assertEquals(
            "915.00 MHz · 82 dB · Recommended",
            ScanChannelPick.rowText(915.0f, -122, isRecommended = true, isCurrent = false),
        )
        assertEquals(
            "920.50 MHz · 60 dB · Current",
            ScanChannelPick.rowText(920.5f, -100, isRecommended = false, isCurrent = true),
        )
        assertEquals(
            "903.00 MHz · 71 dB",
            ScanChannelPick.rowText(903.0f, -111, isRecommended = false, isCurrent = false),
        )
    }

    @Test
    fun `apply and confirm text carry the chosen frequency`() {
        assertEquals("Apply 920.50 MHz to Rocket + Base", ScanChannelPick.applyLabel(920.5f))
        assertEquals("Switch frequency?", ScanChannelPick.CONFIRM_TITLE)
        assertEquals(
            "The rocket and base station switch to 920.50 MHz. Both roll back if the rocket doesn't join.",
            ScanChannelPick.confirmMessage(920.5f),
        )
        assertEquals("Applying 920.50 MHz…", ScanChannelPick.applyingText(920.5f))
        assertEquals(
            "Only channels whose full 250 kHz bandwidth stays inside 902–928 MHz are listed.",
            ScanChannelPick.bandNote(250f),
        )
    }

    // ── A typed frequency (iOS asserts the same) ────────────────────────

    private fun code(id: String) = LoraRegionTable.profiles.first { it.id == id }.code

    @Test
    fun `a typed frequency is read with a point or a comma`() {
        assertEquals(918.2f, ScanChannelPick.parseMHz("918.2"))
        assertEquals(918.2f, ScanChannelPick.parseMHz(" 918,2 "))
        assertEquals(918.2f, ScanChannelPick.parseMHz("918.20049"), "whole kHz")
        for (text in listOf("", "abc", "9.1.8", "-915", "0", "NaN", "Infinity", "99999")) {
            assertNull(ScanChannelPick.parseMHz(text), text)
        }
    }

    @Test
    fun `what may be typed is the region less half the bandwidth`() {
        assertEquals("Frequencies at 250 kHz: 902.125–927.875 MHz.", ScanChannelPick.entryNote(250f, 0))
        assertEquals(
            "Frequencies for IREC at 500 kHz: 902.25–911.75, 912.25–912.75, 913.25–924.75 MHz.",
            ScanChannelPick.entryNote(500f, code("IC")),
        )
        assertEquals("No frequency for IREC fits at 125 kHz.", ScanChannelPick.entryNote(125f, code("IC")))
        assertEquals(
            "Frequencies for Japan at 125 kHz: 922.363–928.037 MHz, every 200 kHz from 922.5 MHz.",
            ScanChannelPick.entryNote(125f, code("JP")),
        )
        // Every end of every range is one that the send takes.
        for (p in LoraRegionTable.profiles.filter { it.gridStepMHz == 0.0 }) {
            val bw = p.maxBwKHz.toFloat()
            for (r in ScanChannelPick.centerRanges(bw, p.code)) {
                for (f in listOf(r.start, r.endInclusive)) {
                    assertTrue(ScanChannelPick.fitsBand(f.toFloat(), bw, p.code), "${p.id} $f")
                }
            }
        }
    }

    @Test
    fun `why a typed frequency cannot be used`() {
        fun problem(text: String, region: Int = 0) =
            ScanChannelPick.entryProblem(text, if (region == 0) 250f else 500f, region, 912.6f)
        assertEquals("Enter a frequency in MHz, such as 915.5.", problem(""))
        assertEquals(ScanChannelPick.ALREADY_ON_CHANNEL, problem("912.6"))
        assertEquals("868.00 MHz can’t be used here.", problem("868"))
        assertEquals("912.00 MHz can’t be used in IREC.", problem("912", code("IC")))
        assertNull(problem("918.2", code("IC")))
        assertEquals("Switch to 918.20 MHz", ScanChannelPick.switchLabel(918.2f))
    }
}
