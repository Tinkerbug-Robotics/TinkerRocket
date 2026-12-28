package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * file_ops binary frames: 0xAA freq scan, 0xCB sensor cal, 0xD0 pad cal,
 * 0xCC/0xCD storage stats — golden walks plus the malformed-frame rejections
 * the iOS parse sites bounds-check.
 */
class FileOpsGoldenTest {

    // --- 0xAA frequency scan ---

    @Test
    fun `scan frame decodes header and per-sample rssi`() {
        val rel = "fileops/scan_0xAA_5samples.bin"
        val side = WireFixtures.sidecar(rel)
        val r = FreqScanResult.decode(WireFixtures.bytes(rel))
        assertNotNull(r)
        assertEquals(side["start_mhz"]!!.jsonPrimitive.float, r.startMhz)
        assertEquals(side["step_khz"]!!.jsonPrimitive.float, r.stepKhz)
        assertEquals(side["n"]!!.jsonPrimitive.int, r.samples.size)
        assertEquals(side["rssi_dbm"]!!.jsonArray.map { it.jsonPrimitive.int },
            r.samples.map { it.rssiDbm })
        // Per-sample frequency mirrors the iOS float math:
        // freq_i = start + (step_khz * i) / 1000.
        r.samples.forEachIndexed { i, sample ->
            assertEquals(r.startMhz + (r.stepKhz * i.toFloat()) / 1000.0f, sample.freqMhz)
        }
    }

    @Test
    fun `scan frame malformed variants return null`() {
        val good = WireFixtures.bytes("fileops/scan_0xAA_5samples.bin")
        // Shorter than the 10-byte header.
        assertNull(FreqScanResult.decode(good.copyOf(9)))
        // Wrong discriminator.
        val wrongDisc = good.copyOf()
        wrongDisc[0] = 0xAB.toByte()
        assertNull(FreqScanResult.decode(wrongDisc))
        // Truncated sample list: header claims n samples but bytes are short.
        assertNull(FreqScanResult.decode(good.copyOf(good.size - 1)))
        // Header-only with n = 0 is valid (empty scan).
        val emptyScan = good.copyOf(10)
        emptyScan[9] = 0
        assertEquals(0, FreqScanResult.decode(emptyScan)!!.samples.size)
    }

    // --- 0xCB sensor cal ---

    @Test
    fun `sensor cal decodes field-for-field`() {
        val rel = "fileops/sensorcal_0xCB_19.bin"
        val side = WireFixtures.sidecar(rel)
        val frame = WireFixtures.bytes(rel)
        assertEquals(0xCB.toByte(), frame[0])
        val s = SensorCalStatus.decode(frame.copyOfRange(1, frame.size))
        assertNotNull(s)
        assertEquals(side["valid"]!!.jsonPrimitive.int != 0, s.valid)
        assertEquals(side["gyro_x"]!!.jsonPrimitive.int, s.gyroX)
        assertEquals(side["gyro_y"]!!.jsonPrimitive.int, s.gyroY)
        assertEquals(side["gyro_z"]!!.jsonPrimitive.int, s.gyroZ)
        assertEquals(side["hg_x"]!!.jsonPrimitive.float, s.hgX)
        assertEquals(side["hg_y"]!!.jsonPrimitive.float, s.hgY)
        assertEquals(side["hg_z"]!!.jsonPrimitive.float, s.hgZ)
    }

    @Test
    fun `sensor cal accepts exactly 19 bytes and rejects 18`() {
        assertNotNull(SensorCalStatus.decode(ByteArray(19)))
        assertNull(SensorCalStatus.decode(ByteArray(18)))
    }

    // --- 0xD0 pad calibration (#1600 phase 5) ---

    @Test
    fun `pad cal status decodes field-for-field`() {
        val rel = "fileops/padcal_0xD0_40.bin"
        val side = WireFixtures.sidecar(rel)
        val frame = WireFixtures.bytes(rel)
        assertEquals(0xD0.toByte(), frame[0])
        assertEquals(1 + PadCalStatus.SIZE, frame.size)
        val s = PadCalStatus.decode(frame.copyOfRange(1, frame.size))
        assertNotNull(s)
        fun i(key: String) = side[key]!!.jsonPrimitive.int
        assertEquals(side["time_us"]!!.jsonPrimitive.long, s.timeUs)
        assertEquals(i("cal_state"), s.calState.raw)
        assertEquals(i("cal_progress"), s.calProgress)
        assertEquals(i("cal_gravity_mg"), s.calGravityMg)
        assertEquals(i("sats_tracked"), s.satsTracked)
        assertEquals(i("sats_no_eph"), s.satsNoEph)
        assertEquals(i("sats_settling"), s.satsSettling)
        assertEquals(i("sats_corrected"), s.satsCorrected)
        assertEquals(i("corr_rms_cm"), s.corrRmsCm)
        assertEquals(i("iono_source"), s.ionoSource.raw)
        assertEquals(i("flags"), s.flags)
        assertEquals(i("iono_gps_day"), s.ionoGpsDay)
        assertEquals(i("iono_age_days"), s.ionoAgeDays)   // i16: the fixture's is negative
        assertEquals(i("pad_fixes"), s.padFixes)
        assertEquals(i("pad_secs"), s.padSecs)
        assertEquals(i("pad_scatter_cm"), s.padScatterCm)
        assertEquals(i("pad_lat_e7"), s.padLatE7)
        assertEquals(i("pad_lon_e7"), s.padLonE7)          // i32: negative (west)
        assertEquals(i("pad_alt_mm"), s.padAltMm)          // i32: negative (below the ellipsoid)
        assertEquals(i("pos_sigma_cm"), s.posSigmaCm)
        // The fixture's flags (0x0F) through the named bits.
        val flags = i("flags")
        assertEquals((flags and 0x01) != 0, s.rawGnss)
        assertEquals((flags and 0x02) != 0, s.filterRunning)
        assertEquals((flags and 0x04) != 0, s.ionoAgeKnown)
        assertEquals((flags and 0x08) != 0, s.padAverage)
        assertEquals((flags and 0x10) != 0, s.padFrozen)
        assertEquals((flags and 0x20) != 0, s.padMismatch)
    }

    @Test
    fun `pad cal status accepts exactly 40 bytes and rejects 39`() {
        assertNotNull(PadCalStatus.decode(ByteArray(40)))
        assertNull(PadCalStatus.decode(ByteArray(39)))
    }

    @Test
    fun `pad cal flag bits decode independently`() {
        fun withFlags(flags: Int): PadCalStatus {
            val raw = ByteArray(40)
            raw[15] = flags.toByte()
            return PadCalStatus.decode(raw)!!
        }
        // PCS_PAD_MISMATCH (0x20): the raw measurements and the receiver's
        // averaged fix disagree by more than 30 m, so the pad corrections are
        // off. It must not read off any of its neighbours, nor they off it.
        withFlags(0x20).let {
            assertEquals(true, it.padMismatch)
            assertEquals(false, it.rawGnss || it.filterRunning || it.ionoAgeKnown ||
                it.padAverage || it.padFrozen)
        }
        withFlags(0x1F).let {
            assertEquals(false, it.padMismatch)
            assertEquals(true, it.rawGnss && it.filterRunning && it.ionoAgeKnown &&
                it.padAverage && it.padFrozen)
        }
        withFlags(0x21).let {
            assertEquals(true, it.rawGnss)
            assertEquals(true, it.padMismatch)
            assertEquals(false, it.filterRunning)
        }
    }

    @Test
    fun `pad cal state and ionosphere source read their raw values`() {
        fun with(state: Int, source: Int): PadCalStatus {
            val raw = ByteArray(40)
            raw[4] = state.toByte()
            raw[14] = source.toByte()
            return PadCalStatus.decode(raw)!!
        }
        assertEquals(PadCalState.REJECTED, with(3, 0).calState)
        assertEquals(PadCalState.REFUSED, with(4, 0).calState)
        assertEquals(PadIonoSource.PAD_SURVEY, with(0, 2).ionoSource)
        // A state from a newer firmware reads as idle rather than throwing.
        assertEquals(PadCalState.IDLE, with(9, 0).calState)
        assertEquals(PadIonoSource.NONE, with(0, 7).ionoSource)
    }

    // --- 0xCC rocket storage ---

    @Test
    fun `rocket storage decodes field-for-field`() {
        val rel = "fileops/storage_rocket_0xCC.bin"
        val side = WireFixtures.sidecar(rel)
        val frame = WireFixtures.bytes(rel)
        assertEquals(0xCC.toByte(), frame[0])
        val s = RocketStorageStats.decode(frame.copyOfRange(1, frame.size))
        assertNotNull(s)
        assertEquals(side["flight_region_blocks"]!!.jsonPrimitive.int, s.flightRegionBlocks)
        assertEquals(side["used_blocks"]!!.jsonPrimitive.int, s.usedBlocks)
        assertEquals(side["free_blocks"]!!.jsonPrimitive.int, s.freeBlocks)
        assertEquals(side["bad_blocks"]!!.jsonPrimitive.int, s.badBlocks)
        assertEquals(side["system_blocks"]!!.jsonPrimitive.int, s.systemBlocks)
        assertEquals(side["flight_count"]!!.jsonPrimitive.int, s.flightCount)
        assertEquals(side["block_size_kb"]!!.jsonPrimitive.int, s.blockSizeKb)
        val flags = side["flags"]!!.jsonPrimitive.int
        assertEquals((flags and 0x01) != 0, s.initialized)
        assertEquals((flags and 0x02) != 0, s.autoEvicted)
        assertEquals((flags and 0x04) != 0, s.blindLaunch)
        assertEquals((flags and 0x08) != 0, s.hearsLaunch)
        // Derived byte accounting (iOS computed properties).
        val blockBytes = s.blockSizeKb.toLong() * 1024
        assertEquals((s.flightRegionBlocks + s.systemBlocks) * blockBytes, s.totalBytes)
        assertEquals(s.usedBlocks * blockBytes, s.usedBytes)
        assertEquals((s.badBlocks + s.systemBlocks) * blockBytes, s.reservedBytes)
        assertEquals(s.freeBlocks * blockBytes, s.freeBytes)
    }

    @Test
    fun `rocket storage accepts exactly 15 bytes and rejects 14`() {
        assertNotNull(RocketStorageStats.decode(ByteArray(15)))
        assertNull(RocketStorageStats.decode(ByteArray(14)))
    }

    @Test
    fun `rocket storage launch flags are their own bits`() {
        fun decode(flags: Int) = RocketStorageStats.decode(ByteArray(15).also { it[14] = flags.toByte() })!!
        assertTrue(decode(0x04).blindLaunch)
        assertFalse(decode(0x04).hearsLaunch)
        assertTrue(decode(0x08).hearsLaunch)
        assertFalse(decode(0x08).blindLaunch)
        // Firmware from before the flag: every bit it knew, and not this one.
        assertFalse(decode(0x07).hearsLaunch)
        // It does not wait for the flight log to come up.
        assertFalse(decode(0x08).initialized)
    }

    // --- 0xCD base-station storage ---

    @Test
    fun `bs storage decodes u64 byte counts field-for-field`() {
        val rel = "fileops/storage_bs_0xCD.bin"
        val side = WireFixtures.sidecar(rel)
        val frame = WireFixtures.bytes(rel)
        assertEquals(0xCD.toByte(), frame[0])
        val s = BaseStationStorageStats.decode(frame.copyOfRange(1, frame.size))
        assertNotNull(s)
        assertEquals(side["total_bytes"]!!.jsonPrimitive.long, s.totalBytes)   // 512 GB > INT32_MAX
        assertEquals(side["used_bytes"]!!.jsonPrimitive.long, s.usedBytes)
        assertEquals(side["free_bytes"]!!.jsonPrimitive.long, s.freeBytes)
        assertEquals(side["backend"]!!.jsonPrimitive.int, s.backend)
        assertEquals((side["flags"]!!.jsonPrimitive.int and 0x01) != 0, s.mounted)
        assertEquals((side["flags"]!!.jsonPrimitive.int and 0x02) != 0, s.fallback)
        assertEquals(maxOf(0L, s.totalBytes - s.usedBytes - s.freeBytes), s.reservedBytes)
    }

    @Test
    fun `bs storage accepts exactly 26 bytes and rejects 25`() {
        assertNotNull(BaseStationStorageStats.decode(ByteArray(26)))
        assertNull(BaseStationStorageStats.decode(ByteArray(25)))
    }

    // #761: the dashboard's fallback warning now keys on BSS_FLAG_FALLBACK
    // rather than inferring the demotion from `backend == 0`, so the bit has to
    // decode independently of the mounted bit sharing the same byte.
    @Test
    fun `bs storage flag bits decode independently`() {
        fun decodeWithFlags(flags: Int): BaseStationStorageStats {
            val raw = ByteArray(26)
            raw[24] = 2            // backend = ext-NAND
            raw[25] = flags.toByte()
            return BaseStationStorageStats.decode(raw)!!
        }

        // Healthy: mounted, on the NAND, no demotion.
        decodeWithFlags(0x01).let {
            assertEquals(true, it.mounted)
            assertEquals(false, it.fallback)
        }
        // The reported failure: mounted, but demoted to internal flash.
        decodeWithFlags(0x03).let {
            assertEquals(true, it.mounted)
            assertEquals(true, it.fallback)
        }
        // bit1 must not be read off the back of bit0.
        decodeWithFlags(0x02).let {
            assertEquals(false, it.mounted)
            assertEquals(true, it.fallback)
        }
        // BSS_FLAG_RETRIED (bit2) is on the wire but not surfaced yet; it must
        // not bleed into either flag above.
        decodeWithFlags(0x05).let {
            assertEquals(true, it.mounted)
            assertEquals(false, it.fallback)
        }
    }
}
