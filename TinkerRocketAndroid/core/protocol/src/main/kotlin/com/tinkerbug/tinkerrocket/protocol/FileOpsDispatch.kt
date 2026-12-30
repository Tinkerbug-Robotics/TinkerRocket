package com.tinkerbug.tinkerrocket.protocol

/**
 * Demux for the FILE_OPS characteristic — multiple binary frame kinds plus
 * two JSON shapes share it, disambiguated by the FIRST byte.  JSON always
 * starts with '{' or '[', so the binary discriminators (0xAA/0xCA..0xD7)
 * can never collide with it.  A port of the switch in iOS
 * `BLEDevice.peripheral(_:didUpdateValueFor:)` plus each branch's parse
 * helper, including the outer length gates those helpers apply BEFORE
 * handing the payload (discriminator stripped) to the shared decoders:
 *
 *   0xAA → frequency-scan result   (full frame → [FreqScanResult.decode])
 *   0xCA → mag-cal status          (gate: frame >= 23 → [MagCalStatus.decode])
 *   0xCB → sensor-cal status       (gate: frame >= 20 → [SensorCalStatus.decode])
 *   0xCC → rocket storage stats    (gate: frame >= 15 → [RocketStorageStats.decode])
 *   0xCD → BS storage stats        (gate: frame >= 27 → [BaseStationStorageStats.decode])
 *   0xCE → pyro-test refusal       (gate: frame >= 4, decoded inline)
 *   0xD0 → pad-cal status          (gate: frame >= 41 → [PadCalStatus.decode])
 *   0xD1 → accel-cal status        (gate: frame >= 41 → [AccelCalStatus.decode])
 *   0xD2 → SDR board IMU mounting  (gate: frame >= 112 → [SdrAlignStatus.decode])
 *   0xD3 → each satellite's C/N0   (gate: frame >= 11 → [GnssSatReport.decode])
 *   0xD4 → its L5 band, the same   (gate: frame >= 11 → [GnssSatReport.decode], l5)
 *   0xD5 → GNSS into the raw filter (gate: frame >= 21 → [RawNavStatus.decode])
 *   0xD6 → a test not started      (gate: frame >= 3, decoded inline)
 *   0xD7 → the board's owner       ([OwnerHello.parse])
 *   0x7B '{' → try ota_status JSON, else file-list parse (which fails on '{')
 *   anything else → file-list JSON array
 *
 * Failure behavior mirrors iOS per branch:
 *  - a malformed 0xAA frame returns [FileOpsMessage.ScanFailed] — iOS clears
 *    the scan-in-progress spinner there (#385), so the session layer needs
 *    the distinction;
 *  - every other malformed frame is silently dropped (iOS logs only) → null.
 *
 * (The 0xCC/0xCD outer gates are one byte WEAKER than the decoders need —
 * frame >= 15/27 but payload SIZE 15/26 — so a frame at exactly the gate
 * still null-drops inside decode, same as iOS.)
 */
public object FileOpsDispatch {

    public fun parse(frame: ByteArray): FileOpsMessage? {
        val first = frame.firstOrNull()?.toInt()?.and(0xFF)
        return when (first) {
            0xAA -> FreqScanResult.decode(frame)
                ?.let { FileOpsMessage.Scan(it) }
                ?: FileOpsMessage.ScanFailed
            0xCA -> {
                if (frame.size < 23) return null
                MagCalStatus.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.MagCal(it) }
            }
            0xCB -> {
                if (frame.size < 20) return null
                SensorCalStatus.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.SensorCal(it) }
            }
            0xCC -> {
                if (frame.size < 15) return null
                RocketStorageStats.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.RocketStorage(it) }
            }
            0xCD -> {
                if (frame.size < 27) return null
                BaseStationStorageStats.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.BsStorage(it) }
            }
            0xCE -> {
                if (frame.size < 4) return null
                FileOpsMessage.PyroRefusal(
                    cmd = frame[1].toInt() and 0xFF,
                    channel = frame[2].toInt() and 0xFF,
                    reason = frame[3].toInt() and 0xFF,
                )
            }
            0xCF -> {
                if (frame.size < 3 || frame[1].toInt() != BleCommandId.END_RESTORED_FLIGHT) return null
                FileOpsMessage.RestoredFlightAnswer(frame[2].toInt() and 0xFF)
            }
            0xD6 -> {
                if (frame.size < 3) return null
                FileOpsMessage.StartRefused(
                    cmd = frame[1].toInt() and 0xFF,
                    reason = frame[2].toInt() and 0xFF,
                )
            }
            0xD0 -> {
                // Before #1600 phase 5 this byte fell through to the
                // file-list parser and was dropped there.
                if (frame.size < 1 + PadCalStatus.SIZE) return null
                PadCalStatus.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.PadCal(it) }
            }
            0xD1 -> {
                // #1629.  Like 0xD0 before it, this byte used to fall
                // through to the file-list parser and be dropped there.  The
                // gate is the low-g's 40 bytes: a flight computer that sends
                // the high-g sends 114, and decode reads that part too.
                if (frame.size < 1 + AccelCalStatus.SIZE) return null
                AccelCalStatus.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.AccelCal(it) }
            }
            0xD2 -> {
                // The gnss-sdr-dev board's IMU mounting, as the flight
                // computer relays the board's report.
                if (frame.size < 1 + SdrAlignStatus.SIZE) return null
                SdrAlignStatus.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.SdrAlign(it) }
            }
            0xD5 -> {
                // How GNSS feeds the raw-GNSS filter's state, for the GNSS
                // page's Navigation Filter card.
                if (frame.size < 1 + RawNavStatus.SIZE) return null
                RawNavStatus.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.RawNav(it) }
            }
            0xD3, 0xD4 -> {
                // The flight computer's per-satellite record, for the GNSS
                // page (0xD4: a raw receiver's L5 band); decode refuses one
                // whose entries are cut.
                if (frame.size < 1 + GnssSatReport.HEADER_SIZE) return null
                GnssSatReport.decode(frame.copyOfRange(1, frame.size))
                    ?.let { FileOpsMessage.GnssSats(it, l5 = first == GnssSatReport.L5_MARKER) }
            }
            OwnerHello.MARKER -> OwnerHello.parse(frame)?.let { FileOpsMessage.Owner(it) }
            0x7B -> {   // '{' → JSON object
                OtaStatusUpdate.parse(frame)?.let { return FileOpsMessage.Ota(it) }
                fileList(frame)
            }
            else -> fileList(frame)   // '[' or anything else (file-list arrays)
        }
    }

    private fun fileList(frame: ByteArray): FileOpsMessage? =
        FileListPage.decode(frame)?.let { FileOpsMessage.FileList(it) }
}

/** One decoded file_ops-characteristic frame. */
public sealed interface FileOpsMessage {

    /** 0xAA — base-station frequency-scan result. */
    public data class Scan(val result: FreqScanResult) : FileOpsMessage

    /**
     * A frame that CLAIMED to be a scan result (leading 0xAA) but failed to
     * decode.  iOS clears `isScanning` on this path so a garbled result
     * can't wedge the scan UI (#385) — session layers must do the same.
     */
    public data object ScanFailed : FileOpsMessage

    /** 0xCA — magnetometer hard-iron cal status (#96). */
    public data class MagCal(val status: MagCalStatus) : FileOpsMessage

    /** 0xCB — gyro + high-g sensor cal readback (#132). */
    public data class SensorCal(val status: SensorCalStatus) : FileOpsMessage

    /** 0xCC — rocket NAND flight-log storage stats. */
    public data class RocketStorage(val stats: RocketStorageStats) : FileOpsMessage

    /** 0xCD — base-station filesystem storage stats. */
    public data class BsStorage(val stats: BaseStationStorageStats) : FileOpsMessage

    /**
     * 0xCE — pyro-test refusal: the OC refused to queue a pyro test ([cmd]
     * 35 continuity / 36 fire, [channel] 1..4).  [reason] 1 = FC rail off (a
     * held pyro command would deliver its fire/ARM pulse at the next
     * power-on), 2 = INFLIGHT, 3 = pack overvoltage (fire only).
     */
    public data class PyroRefusal(
        val cmd: Int,
        val channel: Int,
        val reason: Int,
    ) : FileOpsMessage

    /**
     * 0xCF — what came of the order to end a restored flight (69): 0 passed on
     * to the flight computer, 1 it does not answer, 2 no restored flight runs,
     * 3 ended, 4 not ended within 5 s.
     */
    public data class RestoredFlightAnswer(val result: Int) : FileOpsMessage

    /**
     * 0xD6 — the rocket did not start a simulation, a ground test or a servo
     * test ([cmd] 6, 15 or 24, the command that starts it).  [reason] is from
     * the list of [PyroRefusal]; only 4, it waited too long, is sent.  A base
     * station answers a frequency scan it does not start the same way
     * ([cmd] 60), with 2: a rocket is in flight (#2157).
     */
    public data class StartRefused(val cmd: Int, val reason: Int) : FileOpsMessage

    /** 0xD7 — what the board says of its owner, first of all and after each owner command. */
    public data class Owner(val hello: OwnerHello) : FileOpsMessage

    /**
     * 0xD0 — pad calibration progress (#1600 phase 5): once a second on the
     * ground and at each change, so its arrival alone says the rocket has
     * the firmware that knows command 75.
     */
    public data class PadCal(val status: PadCalStatus) : FileOpsMessage

    /**
     * 0xD1 — the six-face accelerometer calibration (#1629): the stored
     * offset and the last face window.  Only ever an answer to commands
     * 76/77/78 or the close of a face window the app asked for.
     */
    public data class AccelCal(val status: AccelCalStatus) : FileOpsMessage

    /**
     * 0xD2 — the gnss-sdr-dev board's IMU mounting and calibration, as the
     * flight computer relays the board's report: once a second on the
     * ground with the board on J1, at each change, and in answer to command
     * 83.
     */
    public data class SdrAlign(val status: SdrAlignStatus) : FileOpsMessage

    /**
     * 0xD3 — the flight computer's per-satellite record (GNSS_SAT_MSG), about
     * once a second on the ground, for the GNSS page's bars; 0xD4 ([l5]) a raw
     * receiver's L5 band (GNSS_SAT_L5_MSG), with the L1 band's behind 0xD3.
     */
    public data class GnssSats(val report: GnssSatReport, val l5: Boolean = false) : FileOpsMessage

    /**
     * 0xD5 — how GNSS feeds the raw-GNSS filter's state (RAW_NAV_STATUS_MSG),
     * once a second on the ground, for the GNSS page's Navigation Filter card.
     */
    public data class RawNav(val status: RawNavStatus) : FileOpsMessage

    /** '{' JSON with `"type":"ota_status"` (#8 phase 2). */
    public data class Ota(val status: OtaStatusUpdate) : FileOpsMessage

    /** JSON array — one page of the device file list. */
    public data class FileList(val page: FileListPage) : FileOpsMessage
}
