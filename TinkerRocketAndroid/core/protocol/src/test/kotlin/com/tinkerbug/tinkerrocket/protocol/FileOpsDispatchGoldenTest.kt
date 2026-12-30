package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * FileOpsDispatch: every fileops/ golden fixture routed through the
 * first-byte demux (asserting the variant + spot fields against the
 * sidecar), plus the JSON branches and the per-branch failure behaviors the
 * iOS switch pins.
 */
class FileOpsDispatchGoldenTest {

    // ── golden walk over the whole corpus ─────────────────────────────────

    @Test
    fun `every fileops fixture dispatches to the right variant`() {
        val dir = File(WireFixtures.root, "fileops")
        val fixtures = dir.listFiles { f -> f.name.endsWith(".bin") }!!.sortedBy { it.name }
        assertTrue(fixtures.size >= 8, "corpus shrank? found ${fixtures.size} fixtures")

        for (f in fixtures) {
            val rel = "fileops/${f.name}"
            val msg = FileOpsDispatch.parse(WireFixtures.bytes(rel))
            val side = WireFixtures.sidecar(rel)
            when {
                f.name.startsWith("scan_") -> {
                    val m = assertIs<FileOpsMessage.Scan>(msg, rel)
                    assertEquals(side["n"]!!.jsonPrimitive.int, m.result.samples.size, rel)
                    assertEquals(
                        side["start_mhz"]!!.jsonPrimitive.int.toFloat(), m.result.startMhz, rel,
                    )
                }
                f.name.startsWith("magcal_") -> {
                    val m = assertIs<FileOpsMessage.MagCal>(msg, rel)
                    assertEquals(side["sub_type"]!!.jsonPrimitive.int, m.status.subType.raw, rel)
                    assertEquals(
                        side["sample_count"]!!.jsonPrimitive.int, m.status.sampleCount, rel,
                    )
                    assertEquals(side["offset_x"]!!.jsonPrimitive.int, m.status.offsetX, rel)
                    // Length-generation trailers: present in the sidecar only
                    // when present on the wire, else decode defaults to 0.
                    val mask = side["coverage_mask"]?.jsonPrimitive?.long ?: 0L
                    assertEquals(mask, m.status.coverageMask, rel)
                    val partial = side["partial_mask"]?.jsonPrimitive?.long ?: 0L
                    assertEquals(partial, m.status.partialMask, rel)
                }
                f.name.startsWith("sensorcal_") -> {
                    val m = assertIs<FileOpsMessage.SensorCal>(msg, rel)
                    assertEquals(side["valid"]!!.jsonPrimitive.int != 0, m.status.valid, rel)
                    assertEquals(side["gyro_x"]!!.jsonPrimitive.int, m.status.gyroX, rel)
                }
                f.name.startsWith("storage_rocket_") -> {
                    val m = assertIs<FileOpsMessage.RocketStorage>(msg, rel)
                    assertEquals(
                        side["flight_region_blocks"]!!.jsonPrimitive.int,
                        m.stats.flightRegionBlocks, rel,
                    )
                    assertEquals(
                        side["flight_count"]!!.jsonPrimitive.int, m.stats.flightCount, rel,
                    )
                }
                f.name.startsWith("storage_bs_") -> {
                    val m = assertIs<FileOpsMessage.BsStorage>(msg, rel)
                    assertEquals(side["total_bytes"]!!.jsonPrimitive.long, m.stats.totalBytes, rel)
                    assertEquals(side["backend"]!!.jsonPrimitive.int, m.stats.backend, rel)
                }
                f.name.startsWith("padcal_") -> {
                    val m = assertIs<FileOpsMessage.PadCal>(msg, rel)
                    assertEquals(side["cal_state"]!!.jsonPrimitive.int, m.status.calState.raw, rel)
                    assertEquals(side["flags"]!!.jsonPrimitive.int, m.status.flags, rel)
                    assertEquals(side["pad_lat_e7"]!!.jsonPrimitive.int, m.status.padLatE7, rel)
                    assertEquals(side["pos_sigma_cm"]!!.jsonPrimitive.int, m.status.posSigmaCm, rel)
                }
                f.name.startsWith("accelcal_") -> {
                    // Every field the sidecar records: the six-face solve reads
                    // the means and the save's read-back compares the offsets
                    // to 1e-5 m/s², so a byte out of place anywhere matters.
                    // The 114-byte frame's sidecar records the high-g part (and
                    // the low-g's flags, state and n); the 40-byte one has none.
                    val s = assertIs<FileOpsMessage.AccelCal>(msg, rel).status
                    fun f(key: String): Float = side[key]!!.jsonPrimitive.float
                    fun f3(prefix: String): List<Float> = listOf(f("${prefix}_x"), f("${prefix}_y"), f("${prefix}_z"))
                    val flags = side["flags"]!!.jsonPrimitive.int
                    assertEquals(flags, s.flags, rel)
                    assertEquals(flags and 0x01 != 0, s.stored, rel)
                    assertEquals(flags and 0x02 != 0, s.applied, rel)
                    assertEquals(side["face_state"]!!.jsonPrimitive.int, s.faceState.raw, rel)
                    if ("offset_x" in side) assertEquals(f3("offset"), s.offset, rel)
                    if ("face_mean_x" in side) assertEquals(f3("face_mean"), s.faceMean, rel)
                    if ("face_sd_x" in side) assertEquals(f3("face_sd"), s.faceSd, rel)
                    assertEquals(side["face_n"]!!.jsonPrimitive.int, s.faceN, rel)
                    if ("hg_flags" in side) {
                        val h = assertNotNull(s.highG, rel)
                        assertEquals(1 + AccelCalStatus.HIGH_G_SIZE, WireFixtures.bytes(rel).size, rel)
                        assertEquals(f3("hg_face_mean"), h.faceMean, rel)
                        assertEquals(f3("hg_face_sd"), h.faceSd, rel)
                        assertEquals(side["hg_flags"]!!.jsonPrimitive.int, h.flags, rel)
                        assertEquals(side["hg_bias_src"]!!.jsonPrimitive.int, h.biasSource, rel)
                        assertEquals(MATRIX_KEYS.map { f(it) }, h.matrix, rel)
                        assertEquals(f3("hg_bias"), h.bias, rel)
                    } else {
                        assertNull(s.highG, "$rel: a 40-byte frame carries no high-g")
                    }
                }
                f.name.startsWith("sdralign_") -> {
                    // The gnss-sdr-dev board's IMU mounting: every field the
                    // sidecar records, byte-, float- and pose-wise.
                    val s = assertIs<FileOpsMessage.SdrAlign>(msg, rel).status
                    fun i(key: String): Int = side[key]!!.jsonPrimitive.int
                    fun f(key: String): Float = side[key]!!.jsonPrimitive.float
                    assertEquals(1 + SdrAlignStatus.SIZE, WireFixtures.bytes(rel).size, rel)
                    assertEquals(i("ver"), s.ver, rel)
                    assertEquals(i("flags"), s.flags, rel)
                    assertEquals(i("imu"), s.imu, rel)
                    assertEquals(i("have"), s.have.raw, rel)
                    assertEquals(i("from"), s.from, rel)
                    assertEquals(i("saved"), s.saved.raw, rel)
                    assertEquals(i("n_pose"), s.poses.size, rel)
                    assertEquals(i("cal_axes"), s.calAxes, rel)
                    assertEquals(i("last_rest"), s.lastRestRaw, rel)
                    assertEquals(i("gen"), s.gen, rel)
                    assertEquals(i("n_rest"), s.nRest, rel)
                    assertEquals(i("n_pair"), s.nPair, rel)
                    assertEquals(i("cmd_id"), s.cmdId, rel)
                    assertEquals(i("cmd_op"), s.cmdOp, rel)
                    assertEquals(i("cmd_res"), s.cmdResRaw, rel)
                    assertEquals(i("fc_cmd_state"), s.fcCmdStateRaw, rel)
                    assertEquals(i("fc_cmd_op"), s.fcCmdOp, rel)
                    assertEquals(i("fc_cmd_id"), s.fcCmdId, rel)
                    assertEquals(i("rests_sent"), s.restsSent, rel)
                    assertEquals(i("rest_age_ds"), s.restAgeDs, rel)
                    assertEquals(i("board_age_ds"), s.boardAgeDs, rel)
                    assertEquals(f("spread_deg"), s.spreadDeg, rel)
                    assertEquals(f("resid_deg"), s.residDeg, rel)
                    assertEquals(f("cal_rms"), s.calRms, rel)
                    assertEquals(listOf(f("q0"), f("q1"), f("q2"), f("q3")), s.q, rel)
                    assertEquals(listOf(f("scale_x"), f("scale_y"), f("scale_z")), s.scale, rel)
                    assertEquals(listOf(f("bias_x"), f("bias_y"), f("bias_z")), s.bias, rel)
                    assertEquals(
                        listOf(i("pose1_x"), i("pose1_y"), i("pose1_z")).map { it / 127.0 }, s.poses[1].dir, rel,
                    )
                    assertEquals(i("pose5_pairs"), s.poses[5].pairs, rel)
                    assertEquals(f("moved_deg"), s.movedDeg, rel)
                }
                f.name.startsWith("gnsssat_") -> {
                    // The GNSS page's satellites: the header and every entry
                    // field the sidecar records, the unknown place as null.
                    val r = assertIs<FileOpsMessage.GnssSats>(msg, rel).report
                    fun i(key: String): Int = side[key]!!.jsonPrimitive.int
                    fun l(key: String): Long = side[key]!!.jsonPrimitive.long
                    assertEquals(1 + GnssSatReport.HEADER_SIZE + r.sats.size * GnssSatReport.ENTRY_SIZE,
                        WireFixtures.bytes(rel).size, rel)
                    assertEquals(l("time_us"), r.timeUs, rel)
                    assertEquals(l("itow_ms"), r.itowMs, rel)
                    assertEquals(i("num_svs"), r.numSvs, rel)
                    assertEquals(i("num_blocks"), r.sats.size, rel)
                    val s0 = r.sats[0]
                    assertEquals(i("sat0_gnss_id"), s0.gnssId, rel)
                    assertEquals(i("sat0_sv_id"), s0.svId, rel)
                    assertEquals(i("sat0_cno"), s0.cnoDbHz, rel)
                    assertEquals(i("sat0_elev"), s0.elevationDeg, rel)
                    assertEquals(i("sat0_azim_2deg") * 2, s0.azimuthDeg, rel)
                    assertEquals(i("sat0_flags"), s0.flags, rel)
                    assertTrue(s0.usedInFix, rel)
                    assertEquals("G12", s0.label, rel)
                    assertEquals(i("sat1_elev"), r.sats[1].elevationDeg, rel)
                    assertEquals(i("sat1_flags"), r.sats[1].flags, rel)
                    assertEquals(i("sat2_azim_2deg") * 2, r.sats[2].azimuthDeg, rel)
                    assertEquals(i("sat3_gnss_id"), r.sats[3].gnssId, rel)
                    assertEquals(GnssConstellation.GLONASS, r.sats[3].constellation, rel)
                    assertEquals(-128, i("sat3_elev"), rel)
                    assertEquals(255, i("sat3_azim_2deg"), rel)
                    assertNull(r.sats[3].elevationDeg, rel)
                    assertNull(r.sats[3].azimuthDeg, rel)
                    assertEquals("R05", r.sats[3].label, rel)
                    assertFalse(assertIs<FileOpsMessage.GnssSats>(msg, rel).l5, rel)
                    // a cut record is dropped
                    assertNull(FileOpsDispatch.parse(WireFixtures.bytes(rel).dropLast(1).toByteArray()), rel)
                }
                f.name.startsWith("gnsssatl5_") -> {
                    // A raw receiver's L5 band: the same record, marked l5.
                    val m = assertIs<FileOpsMessage.GnssSats>(msg, rel)
                    assertTrue(m.l5, rel)
                    val r = m.report
                    fun i(key: String): Int = side[key]!!.jsonPrimitive.int
                    fun l(key: String): Long = side[key]!!.jsonPrimitive.long
                    assertEquals(1 + GnssSatReport.HEADER_SIZE + r.sats.size * GnssSatReport.ENTRY_SIZE,
                        WireFixtures.bytes(rel).size, rel)
                    assertEquals(l("time_us"), r.timeUs, rel)
                    assertEquals(l("itow_ms"), r.itowMs, rel)
                    assertEquals(i("num_svs"), r.numSvs, rel)
                    assertEquals(i("num_blocks"), r.sats.size, rel)
                    assertEquals(i("sat0_gnss_id"), r.sats[0].gnssId, rel)
                    assertEquals(i("sat0_sv_id"), r.sats[0].svId, rel)
                    assertEquals(i("sat0_cno"), r.sats[0].cnoDbHz, rel)
                    assertEquals(i("sat1_gnss_id"), r.sats[1].gnssId, rel)
                    assertEquals(i("sat1_cno"), r.sats[1].cnoDbHz, rel)
                    assertEquals("E07", r.sats[1].label, rel)
                    assertNull(FileOpsDispatch.parse(WireFixtures.bytes(rel).dropLast(1).toByteArray()), rel)
                }
                f.name.startsWith("rawnav_") -> {
                    // How GNSS feeds the raw-GNSS filter: every field the
                    // sidecar records, in the units the page shows.
                    val m = assertIs<FileOpsMessage.RawNav>(msg, rel)
                    val r = m.status
                    fun i(key: String): Int = side[key]!!.jsonPrimitive.int
                    assertEquals(side["time_us"]!!.jsonPrimitive.long, r.timeUs, rel)
                    assertEquals(i("flags"), r.flags, rel)
                    assertTrue(r.running && r.aided && !r.headingUnset, rel)
                    assertEquals(i("used_pr"), r.usedRanges, rel)
                    assertEquals(i("rejected_pr"), r.refusedRanges, rel)
                    assertEquals(i("used_rr"), r.usedDopplers, rel)
                    assertEquals(i("rejected_rr"), r.refusedDopplers, rel)
                    assertEquals(i("pos_sigma_cm") / 100.0, r.positionSigmaM, 1e-9, rel)
                    assertEquals(i("vel_sigma_mmps") / 1000.0, r.velocitySigmaMps, 1e-9, rel)
                    assertEquals(i("hdg_sigma_cdeg") / 100.0, r.headingSigmaDeg, 1e-9, rel)
                    assertEquals(i("pr_resid_cm") / 100.0, r.rangeResidualM!!, 1e-9, rel)
                    assertEquals(RawNavStatus.NO_RESIDUAL, i("rr_resid_mmps"), rel)
                    assertNull(r.dopplerResidualMps, rel)
                    assertNull(FileOpsDispatch.parse(WireFixtures.bytes(rel).dropLast(1).toByteArray()), rel)
                }
                else -> throw AssertionError("unmapped fixture $rel — extend this walk")
            }
        }
    }

    // ── JSON branches ─────────────────────────────────────────────────────

    @Test
    fun `open-brace routes to ota_status when the type matches`() {
        val msg = FileOpsDispatch.parse(
            """{"type":"ota_status","state":"writing","bytes":40960}""".encodeToByteArray(),
        )
        val m = assertIs<FileOpsMessage.Ota>(msg)
        assertEquals(OtaStatusUpdate.State.WRITING, m.status.state)
        assertEquals(40960L, m.status.bytes)
    }

    @Test
    fun `open-brace non-ota json falls through to file-list and drops`() {
        // iOS: OTAStatusUpdate.parse fails → parseFileList → array decode of
        // an object fails → logged and dropped.
        assertNull(FileOpsDispatch.parse("""{"type":"config"}""".encodeToByteArray()))
        assertNull(FileOpsDispatch.parse("""{"name":"x.bin","size":1}""".encodeToByteArray()))
    }

    @Test
    fun `array routes to file list`() {
        val msg = FileOpsDispatch.parse(
            """[{"name":"flight_20260722_101010.bin","size":1024}]""".encodeToByteArray(),
        )
        val m = assertIs<FileOpsMessage.FileList>(msg)
        assertEquals(1, m.page.files.size)
        assertEquals("flight_20260722_101010.bin", m.page.files[0].name)
        assertEquals(1024L, m.page.files[0].size)
        assertEquals(false, m.page.hasMore)
    }

    @Test
    fun `empty and garbage frames drop silently`() {
        assertNull(FileOpsDispatch.parse(ByteArray(0)))
        assertNull(FileOpsDispatch.parse("not json".encodeToByteArray()))
    }

    // ── per-branch failure behavior ───────────────────────────────────────

    @Test
    fun `malformed scan frame is ScanFailed - session must clear the spinner`() {
        val good = WireFixtures.bytes("fileops/scan_0xAA_5samples.bin")
        // Truncated below the 10-byte header.
        assertEquals(FileOpsMessage.ScanFailed, FileOpsDispatch.parse(good.copyOf(9)))
        // Header claims more samples than the frame carries.
        assertEquals(FileOpsMessage.ScanFailed, FileOpsDispatch.parse(good.copyOf(good.size - 1)))
    }

    @Test
    fun `binary status frames below the outer length gate drop silently`() {
        // Outer gates (frame length INCLUDING discriminator): 23 / 20 / 15 / 27.
        assertNull(FileOpsDispatch.parse(ByteArray(22) { if (it == 0) 0xCA.toByte() else 0 }))
        assertNull(FileOpsDispatch.parse(ByteArray(19) { if (it == 0) 0xCB.toByte() else 0 }))
        assertNull(FileOpsDispatch.parse(ByteArray(14) { if (it == 0) 0xCC.toByte() else 0 }))
        assertNull(FileOpsDispatch.parse(ByteArray(26) { if (it == 0) 0xCD.toByte() else 0 }))
        // 0xCC at exactly the (weaker) outer gate of 15 still drops inside
        // decode (payload 14 < 15) — same net behavior as iOS.
        assertNull(FileOpsDispatch.parse(ByteArray(15) { if (it == 0) 0xCC.toByte() else 0 }))
        // At the decoder's real minimum they parse.
        assertIs<FileOpsMessage.RocketStorage>(
            FileOpsDispatch.parse(ByteArray(16) { if (it == 0) 0xCC.toByte() else 0 }),
        )
        assertIs<FileOpsMessage.BsStorage>(
            FileOpsDispatch.parse(ByteArray(27) { if (it == 0) 0xCD.toByte() else 0 }),
        )
    }

    @Test
    fun `pad cal status needs the whole 41-byte frame`() {
        // [0xD0][PadCalStatusData 40 B].  One byte short is dropped like the
        // other malformed binaries — and never reaches the file-list parser,
        // where an unknown first byte used to go.
        assertNull(FileOpsDispatch.parse(ByteArray(40) { if (it == 0) 0xD0.toByte() else 0 }))
        val m = assertIs<FileOpsMessage.PadCal>(
            FileOpsDispatch.parse(ByteArray(41) { if (it == 0) 0xD0.toByte() else 0 }),
        )
        assertEquals(PadCalState.IDLE, m.status.calState)
    }

    @Test
    fun `accel cal status needs the whole 41-byte frame`() {
        // [0xD1][AccelCalStatusData 40 B] (#1629).  One byte short is dropped,
        // and never reaches the file-list parser.
        assertNull(FileOpsDispatch.parse(ByteArray(40) { if (it == 0) 0xD1.toByte() else 0 }))
        val m = assertIs<FileOpsMessage.AccelCal>(
            FileOpsDispatch.parse(ByteArray(41) { if (it == 0) 0xD1.toByte() else 0 }),
        )
        assertEquals(AccelFaceState.IDLE, m.status.faceState)
        assertFalse(m.status.stored)
        assertFalse(m.status.applied)
        // A face_state this app does not know reads as IDLE, which the face
        // sequencing ignores, rather than as a result.
        val odd = ByteArray(41).also { it[0] = 0xD1.toByte(); it[2] = 9 }
        assertEquals(AccelFaceState.IDLE, assertIs<FileOpsMessage.AccelCal>(FileOpsDispatch.parse(odd)).status.faceState)
    }

    @Test
    fun `accel cal high-g golden decodes every high-g field`() {
        // [0xD1][AccelCalStatusData 40 B][AccelCalHighGStatus 74 B], 115 on
        // the wire: the golden the C++ side packs from the real structs.
        val rel = "fileops/accelcal_0xD1_114.bin"
        val frame = WireFixtures.bytes(rel)
        val side = WireFixtures.sidecar(rel)
        fun f(key: String): Float = side[key]!!.jsonPrimitive.float
        assertEquals(115, frame.size)
        val s = assertIs<FileOpsMessage.AccelCal>(FileOpsDispatch.parse(frame)).status
        assertEquals(side["face_n"]!!.jsonPrimitive.int, s.faceN)
        val h = assertNotNull(s.highG)
        assertEquals(listOf(f("hg_face_mean_x"), f("hg_face_mean_y"), f("hg_face_mean_z")), h.faceMean)
        assertEquals(listOf(f("hg_face_sd_x"), f("hg_face_sd_y"), f("hg_face_sd_z")), h.faceSd)
        assertEquals(side["hg_flags"]!!.jsonPrimitive.int, h.flags)
        assertEquals(side["hg_bias_src"]!!.jsonPrimitive.int, h.biasSource)
        assertEquals(MATRIX_KEYS.map { f(it) }, h.matrix)
        assertEquals(listOf(f("hg_bias_x"), f("hg_bias_y"), f("hg_bias_z")), h.bias)
        assertTrue(h.stored)
        assertTrue(h.applied)
        assertTrue(h.hasBias)
        assertEquals(HighGBiasSource.SIX_FACES, h.source)
        // Its first 40 bytes are the 40-byte golden's, field for field.
        val short = assertIs<FileOpsMessage.AccelCal>(
            FileOpsDispatch.parse(WireFixtures.bytes("fileops/accelcal_0xD1_40.bin")),
        ).status
        assertEquals(short, s.copy(highG = null))
    }

    @Test
    fun `a 40-byte accel cal frame carries no high-g, nor does one cut inside it`() {
        // An older flight computer, or an older out computer relaying only the
        // first 40 bytes: the low-g alone.
        val short = assertIs<FileOpsMessage.AccelCal>(
            FileOpsDispatch.parse(WireFixtures.bytes("fileops/accelcal_0xD1_40.bin")),
        ).status
        assertNull(short.highG)
        // A frame cut anywhere inside the high-g part is still read as the low-g.
        val long = WireFixtures.bytes("fileops/accelcal_0xD1_114.bin")
        for (cut in listOf(41, 42, 100, 114)) {
            val s = assertIs<FileOpsMessage.AccelCal>(FileOpsDispatch.parse(long.copyOf(cut)), "cut at $cut").status
            assertNull(s.highG, "cut at $cut")
            assertEquals(side114FaceN(), s.faceN)
        }
        assertNotNull(assertIs<FileOpsMessage.AccelCal>(FileOpsDispatch.parse(long)).status.highG)
        // A bias source this app does not know is kept raw, with no name.
        val odd = long.copyOf().also { it[1 + 65] = 9 }
        val h = assertNotNull(assertIs<FileOpsMessage.AccelCal>(FileOpsDispatch.parse(odd)).status.highG)
        assertEquals(9, h.biasSource)
        assertNull(h.source)
    }

    private fun side114FaceN(): Int =
        WireFixtures.sidecar("fileops/accelcal_0xD1_114.bin")["face_n"]!!.jsonPrimitive.int

    private companion object {
        /** M's entries in a sidecar, row-major. */
        val MATRIX_KEYS = listOf("m00", "m01", "m02", "m10", "m11", "m12", "m20", "m21", "m22")
    }

    @Test
    fun `pyro refusal frame parses and truncated ones drop`() {
        // [0xCE][refused cmd][channel][reason] — OC sendPyroTestRefusal.
        val msg = FileOpsDispatch.parse(byteArrayOf(0xCE.toByte(), 36, 2, 1))
        val m = assertIs<FileOpsMessage.PyroRefusal>(msg)
        assertEquals(36, m.cmd)
        assertEquals(2, m.channel)
        assertEquals(1, m.reason)
        // Below the 4-byte gate → dropped like the other malformed binaries.
        assertNull(FileOpsDispatch.parse(byteArrayOf(0xCE.toByte(), 35, 1)))
    }

    @Test
    fun `a test that was not started parses and a cut frame drops`() {
        // [0xD6][the command that starts it][reason] — OC sendStartRefusal.
        val msg = FileOpsDispatch.parse(byteArrayOf(0xD6.toByte(), 15, 4))
        assertEquals(FileOpsMessage.StartRefused(cmd = 15, reason = 4), msg)
        assertNull(FileOpsDispatch.parse(byteArrayOf(0xD6.toByte(), 15)))
    }

    @Test
    fun `the end of a restored flight parses and a cut frame drops`() {
        // [0xCF][69][result] — the OC's answer to command 69.
        val msg = FileOpsDispatch.parse(byteArrayOf(0xCF.toByte(), 69, 3))
        assertEquals(FileOpsMessage.RestoredFlightAnswer(result = 3), msg)
        assertNull(FileOpsDispatch.parse(byteArrayOf(0xCF.toByte(), 69)))
        assertNull(FileOpsDispatch.parse(byteArrayOf(0xCF.toByte(), 70, 3)))
    }

    @Test
    fun `magcal golden frame also dispatches through the demux`() {
        // The MagCalStatusTest suite covers decode() in depth; this pins the
        // demux path (discriminator stripped, ≥23 gate) end-to-end.
        val msg = FileOpsDispatch.parse(WireFixtures.bytes("fileops/magcal_0xCA_len36.bin"))
        val m = assertIs<FileOpsMessage.MagCal>(msg)
        assertEquals(MagCalSubType.APPLIED, m.status.subType)
    }
}
