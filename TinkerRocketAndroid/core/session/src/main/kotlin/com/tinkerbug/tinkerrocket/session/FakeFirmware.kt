package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.LeBuffer
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.launch
import com.tinkerbug.tinkerrocket.protocol.AccelCalStatus
import com.tinkerbug.tinkerrocket.protocol.HighGBiasSource
import com.tinkerbug.tinkerrocket.protocol.HighGCalApply
import com.tinkerbug.tinkerrocket.protocol.PadCalStatus
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.SensorCalStatus
import java.math.BigDecimal
import java.math.RoundingMode

/**
 * Scripted [BleTransport] modeling an OC / BS peripheral for virtual-time
 * session tests — the "device side" of the seam, so DeviceSession's connect
 * choreography, demux routing, and download engine run against deterministic,
 * configurable firmware behavior.
 *
 * Behavior modeled (mirroring the real firmware paths the iOS app exercises):
 *  - CCCD enables gate notification delivery per characteristic (a
 *    notification to an un-subscribed characteristic is dropped, like BLE);
 *  - cmd 20 answers with canned config + config_pyro (+ an optional
 *    config_pyro_lim) + config_identity JSON (each individually nullable)
 *    plus an optional fc_identity and the OC's
 *    connect-time guid_target echo push;
 *  - cmd 28 echoes guid_target with seq bump + rc rules (accept → GEO_ACTIVE
 *    + f32-rounded coordinates; reject → rc set, target state untouched);
 *  - cmd 2 stages a 5-per-page file-list JSON for the EXPLICIT read that
 *    iOS/DeviceSession issue 0.5 s later (NOT a notification);
 *  - cmd 4 serves file bytes as `[offset u32][len u16][flags u8][data]`
 *    chunk notifications with EOF, with scripted failure modes (dropped
 *    chunk, duplicate EOF, EOF|ABORT, legacy no-EOF, mid-transfer stall,
 *    scrambled offset fields);
 *  - cmd 50 emits a scripted mag-cal ladder of 0xCA frames;
 *  - cmd 60 emits a scripted 0xAA scan result;
 *  - cmd 8 optionally answers with a pwr_pin_on telemetry frame;
 *  - with [pyroConfigEcho], cmd 34 is held as the rocket's pyro config and
 *    stated back as config_pyro + config_pyro_lim ([pyroReadbackJson]),
 *    then and in every later cmd 20 answer;
 *  - with an [accelCal] board, cmds 76, 77 and 80 answer with its 0xD1
 *    frame as the flight computer does (#1629), the high-g part included
 *    unless it models an older flight or out computer;
 *  - a command's write is acknowledged at once, or when a test lets it be
 *    ([holdsAcknowledgementOf]), or never ([refusesWriteOf]).
 *
 * With [answersCommands] off it only records and acknowledges, and the test
 * plays every report.
 *
 * Every reply has a per-op latency knob so tests can order events
 * deterministically under runTest virtual time.  All GATT ops are recorded
 * in [ops] (plus raw command frames in [commandFrames]) for choreography
 * ORDER assertions.
 */
public class FakeFirmware(
    /** Scope for delayed replies — the test's backgroundScope. */
    private val scope: CoroutineScope,
) : BleTransport {

    // ── Op recording ─────────────────────────────────────────────────────

    /**
     * Every transport op in call order, formatted:
     * `connect`, `mtu:<target>`, `cccd:<CHAR>`, `write:<CHAR>:<first byte>`,
     * `read:<CHAR>`, `rssi`, `disconnect`.
     */
    public val ops: MutableList<String> = mutableListOf()

    /** Raw frames written to the COMMAND characteristic, in order. */
    public val commandFrames: MutableList<ByteArray> = mutableListOf()

    /** cmd-45 focus pins received, in order. */
    public val focusPins: MutableList<Int> = mutableListOf()

    /** Notifications dropped because the characteristic had no CCCD enable. */
    public var droppedNotifications: Int = 0
        private set

    // ── Script knobs ─────────────────────────────────────────────────────

    /** MTU granted on requestMtu. */
    public var mtu: Int = 517

    /** RSSI returned by readRssi(). */
    public var rssi: Int = -50

    // cmd 20 replies (each nullable = "device doesn't send it").
    public var configReplyDelayMs: Long = 0
    public var configJson: String? = DEFAULT_CONFIG_JSON
    public var configPyroJson: String? = DEFAULT_CONFIG_PYRO_JSON
    /** The ascent channels' other limits, right after config_pyro; null (the
     *  default) = a rocket with no ascent channel, or older firmware. */
    public var configPyroLimJson: String? = null
    public var configIdentityJson: String? = DEFAULT_IDENTITY_JSON
    public var fcIdentityJson: String? = null

    /**
     * A base station's transmit slots (#1676): reported as `lts` in the
     * config readback and set by cmd 82, which answers with a fresh readback,
     * as the base station's firmware does. null (the default) = firmware that
     * predates the setting: no `lts`, and cmd 82 is ignored.
     */
    public var txSlots: Boolean? = null

    /**
     * How long a base station's move to another LoRa config (cmd 10) takes
     * until it reports it, the rocket following. null (the default) = it is
     * never reported, as when the rocket does not follow.
     */
    public var loraMoveMs: Long? = null

    /** OC pushes the guid_target echo in the connect-time readback (#435). */
    public var pushEchoWithConfig: Boolean = true

    // Flight-stabilization-echo state (the FC-authoritative aim point).
    public var echoSeq: Int = 5
    public var echoStatus: Int = 0        // GUID_TGT_NONE
    public var echoLastRc: Int = 0        // GUID_RC_NONE
    public var echoLat: Double = 0.0
    public var echoLon: Double = 0.0
    public var echoAltM: Int = 0
    public var echoReplyDelayMs: Long = 0

    /** rc for the NEXT processed cmd 28 (1 = ACCEPTED; 2..6 = reject codes). */
    public var flightStabilizationRc: Int = 1

    /** false models pre-#435 firmware: cmd 28 is silently ignored. */
    public var respondToFlightStabilizationPoint: Boolean = true

    // Files.
    public val deviceFiles: MutableList<FakeFile> = mutableListOf()
    public var downloadScript: DownloadScript = DownloadScript()

    // Mag-cal ladder served on cmd 50 (raw 0xCA frames, in order).
    public var magCalLadder: List<ByteArray> = emptyList()
    public var magCalFrameDelayMs: Long = 0

    // Frequency scan reply served on cmd 60.
    public var scanResponse: ByteArray? = null
    public var scanReplyDelayMs: Long = 0

    /** Non-null: cmd 8 answers with a pwr_pin_on telemetry frame after this delay. */
    public var powerToggleReplyDelayMs: Long? = null

    /**
     * false: this firmware answers nothing by itself.  Commands are recorded
     * and acknowledged, and a test plays every report ([emitTelemetryJson]).
     */
    public var answersCommands: Boolean = true

    /**
     * Commands whose acknowledgement waits for [acknowledgeWrites]: recorded
     * and answered as ever, but the write is not over until then.
     */
    public var holdsAcknowledgementOf: (ByteArray) -> Boolean = { false }
    private val heldWrites = mutableListOf<CompletableDeferred<Unit>>()

    /** Acknowledge the held writes up to the [n]th, counted from 1 since this firmware was made. */
    public fun acknowledgeWrites(n: Int) {
        heldWrites.take(n).forEach { it.complete(Unit) }
    }

    /** The [n]th held write fails, counted as by [acknowledgeWrites]. */
    public fun failWrite(n: Int) {
        heldWrites[n - 1].completeExceptionally(IllegalStateException("write not acknowledged"))
    }

    /** Commands the board never acknowledges: the write fails. */
    public var refusesWriteOf: (ByteArray) -> Boolean = { false }

    /**
     * true: a cmd 34 frame is taken as the rocket's pyro config (a shorter
     * one zero-filled, as the out computer does; none refused) and stated
     * back as the flight computer's: config_pyro, then config_pyro_lim, at
     * once and in every later cmd 20 answer ([configPyroJson] and
     * [configPyroLimJson] are replaced).  false (the default): cmd 34 is
     * recorded and nothing else.
     */
    public var pyroConfigEcho: Boolean = false

    /**
     * Non-null: a flight computer with the six-face calibration behind this
     * link, answering 76, 77 and 80 with its 0xD1 frame (#1629).  Null keeps
     * them unanswered, for tests that script each frame themselves.
     */
    public var accelCal: AccelCalBoard? = null

    // ── Transport implementation ─────────────────────────────────────────

    private val _events = MutableSharedFlow<TransportEvent>(extraBufferCapacity = 1024)
    override val events: Flow<TransportEvent> = _events

    /** Characteristics whose CCCD write succeeded (#1066 asserts on this). */
    public val notifying: MutableSet<TrCharacteristic> = mutableSetOf()
    private var stagedFileOpsRead: ByteArray = ByteArray(0)

    override suspend fun connect() {
        ops += "connect"
    }

    /** #1066: make `requestMtu` throw, the way a real stack can. */
    public var failMtu: Boolean = false

    /** #1066: characteristics whose CCCD write throws. */
    public val failCccdFor: MutableSet<TrCharacteristic> = mutableSetOf()

    override suspend fun requestMtu(target: Int): Int {
        ops += "mtu:$target"
        if (failMtu) throw IllegalStateException("requestMtu refused")
        check(_events.tryEmit(TransportEvent.MtuChanged(mtu)))
        return mtu
    }

    override suspend fun enableNotifications(char: TrCharacteristic) {
        ops += "cccd:${char.name}"
        if (char in failCccdFor) throw IllegalStateException("CCCD write failed for $char")
        notifying += char
    }

    /** How long each [writeIf] waits for its turn, as behind an op that hangs in the real queue. */
    public var writeIfWaitMs: Long = 0

    override suspend fun writeIf(
        char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean, stillWanted: () -> Boolean,
    ): Boolean {
        if (writeIfWaitMs > 0) delay(writeIfWaitMs)
        return super.writeIf(char, bytes, withResponse, stillWanted)
    }

    override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) {
        ops += "write:${char.name}:${bytes.firstOrNull()?.toInt()?.and(0xFF) ?: -1}"
        if (char == TrCharacteristic.FILE_TRANSFER) {
            if (chunkWriteDelayMs > 0) kotlinx.coroutines.delay(chunkWriteDelayMs)
            otaChunks += bytes.copyOf()
            // Scripted mid-pump rejection: real firmware answers a bad chunk
            // with verify_failed while the pump is still running.
            failOtaAtChunk?.let { n ->
                if (otaChunks.size >= n) {
                    failOtaAtChunk = null
                    emitOtaStatus("verify_failed", err = failOtaError)
                }
            }
            return
        }
        if (char == TrCharacteristic.COMMAND && bytes.isNotEmpty()) {
            commandFrames += bytes.copyOf()
            if (refusesWriteOf(bytes)) throw IllegalStateException("write not acknowledged")
            if (answersCommands) handleCommand(bytes[0].toInt() and 0xFF, bytes.copyOfRange(1, bytes.size))
            if (holdsAcknowledgementOf(bytes)) CompletableDeferred<Unit>().also { heldWrites += it }.await()
        }
    }

    /** Raw OTA chunk frames written to FILE_TRANSFER, in order. */
    public val otaChunks: MutableList<ByteArray> = mutableListOf()

    /** Emit verify_failed once this many chunks have landed (null = never). */
    public var failOtaAtChunk: Int? = null
    public var failOtaError: String = "bad_offset"

    /**
     * Per-chunk write cost.  0 keeps tests fast, but a real link takes a
     * millisecond or two per write — set this when a test needs status
     * notifications to interleave with the pump the way they do on air.
     */
    public var chunkWriteDelayMs: Long = 0

    /** Emit an `ota_status` notification on the file-ops characteristic. */
    public fun emitOtaStatus(
        state: String,
        bytes: Long = 0,
        err: String? = null,
        fw: String? = null,
    ) {
        val sb = StringBuilder("""{"type":"ota_status","state":"""")
        sb.append(state).append('"').append(",\"bytes\":").append(bytes)
        if (err != null) sb.append(",\"err\":\"").append(err).append('"')
        if (fw != null) sb.append(",\"fw\":\"").append(fw).append('"')
        sb.append('}')
        emitFileOpsFrame(sb.toString().toByteArray())
    }

    /** Connection-priority calls the OTA pump makes, for assertions. */
    public val priorityCalls: MutableList<String> = mutableListOf()

    override fun requestConnectionPriorityHigh() {
        priorityCalls += "high"
    }

    override fun releaseConnectionPriority() {
        priorityCalls += "release"
    }

    override suspend fun read(char: TrCharacteristic): ByteArray {
        ops += "read:${char.name}"
        return if (char == TrCharacteristic.FILE_OPS) stagedFileOpsRead else ByteArray(0)
    }

    override suspend fun readRssi(): Int {
        ops += "rssi"
        return rssi
    }

    override fun disconnect() {
        ops += "disconnect"
        fireDisconnect()
    }

    // ── Test controls ────────────────────────────────────────────────────

    /** Emit a Disconnected event (link drop / device reboot). */
    public fun fireDisconnect(reason: Int = 0) {
        check(_events.tryEmit(TransportEvent.Disconnected(reason)))
    }

    /** Emit a raw notification, gated on the characteristic's CCCD. */
    public fun emitNotification(char: TrCharacteristic, bytes: ByteArray) {
        if (char !in notifying) {
            droppedNotifications += 1
            return
        }
        check(_events.tryEmit(TransportEvent.Notification(char, bytes)))
    }

    public fun emitTelemetryJson(json: String): Unit =
        emitNotification(TrCharacteristic.TELEMETRY, json.encodeToByteArray())

    public fun emitFileOpsFrame(frame: ByteArray): Unit =
        emitNotification(TrCharacteristic.FILE_OPS, frame)

    public fun emitFileTransferFrame(frame: ByteArray): Unit =
        emitNotification(TrCharacteristic.FILE_TRANSFER, frame)

    /**
     * Emit a minimal live telemetry frame ("fs" packs pwr_pin_on at bit 4;
     * "rid"/"run" mark a BS-relayed frame, "rui" the board the base station
     * says it is and "dup" a board ID it thinks two share; "ds"/"age"
     * the #95 freshness).
     */
    public fun emitTelemetry(
        state: String = "READY",
        pwrPinOn: Boolean = false,
        sourceRocketId: Int? = null,
        sourceUnitName: String? = null,
        dataStatusRaw: Int? = null,
        dataAgeMs: Long? = null,
        sourceUnitId: String? = null,
        duplicateId: Int? = null,
    ) {
        val sb = StringBuilder("""{"st":"$state","fs":${if (pwrPinOn) 0x10 else 0}""")
        sourceRocketId?.let { sb.append(""","rid":$it""") }
        sourceUnitName?.let { sb.append(""","run":"$it"""") }
        sourceUnitId?.let { sb.append(""","rui":"$it"""") }
        duplicateId?.let { sb.append(""","dup":$it""") }
        dataStatusRaw?.let { sb.append(""","ds":$it""") }
        dataAgeMs?.let { sb.append(""","age":$it""") }
        sb.append("}")
        emitTelemetryJson(sb.toString())
    }

    // ── Frame builders ───────────────────────────────────────────────────

    /** `[offset u32 LE][len u16 LE][flags u8][data]` file-transfer chunk. */
    public fun chunkFrame(offset: Long, data: ByteArray, flags: Int): ByteArray {
        val out = ByteArray(7 + data.size)
        out[0] = offset.toByte()
        out[1] = (offset ushr 8).toByte()
        out[2] = (offset ushr 16).toByte()
        out[3] = (offset ushr 24).toByte()
        out[4] = data.size.toByte()
        out[5] = (data.size ushr 8).toByte()
        out[6] = flags.toByte()
        data.copyInto(out, 7)
        return out
    }

    /** `[0xCA][22-byte legacy MagCalStatusData payload]` frame. */
    public fun magCalStatusFrame(
        subType: Int,
        sampleCount: Int = 0,
        coverageBins: Int = 0,
        rejectCode: Int = 0,
        instFieldUtX10: Int = 0,
        offsetX: Int = 0,
    ): ByteArray {
        val p = ByteArray(23)
        p[0] = 0xCA.toByte()
        // payload[0..3] time_us = 0
        p[1 + 4] = subType.toByte()
        p[1 + 5] = coverageBins.toByte()
        p[1 + 6] = sampleCount.toByte()
        p[1 + 7] = (sampleCount ushr 8).toByte()
        p[1 + 8] = instFieldUtX10.toByte()
        p[1 + 9] = (instFieldUtX10 ushr 8).toByte()
        p[1 + 10] = offsetX.toByte()
        p[1 + 11] = (offsetX ushr 8).toByte()
        // the other offsets / R / residual left 0
        p[1 + 20] = rejectCode.toByte()
        return p
    }

    /**
     * `[0xCB][valid u8][gyro i16 x3][hg f32 x3]` sensor-cal status frame
     * (#1059 — the twin of [magCalStatusFrame]).
     */
    public fun sensorCalStatusFrame(
        valid: Boolean = true,
        gyroX: Int = 0, gyroY: Int = 0, gyroZ: Int = 0,
        hgX: Float = 0f, hgY: Float = 0f, hgZ: Float = 0f,
    ): ByteArray {
        val p = ByteArray(1 + SensorCalStatus.SIZE)
        p[0] = 0xCB.toByte()
        p[1] = if (valid) 1 else 0
        fun i16(at: Int, v: Int) { p[at] = v.toByte(); p[at + 1] = (v ushr 8).toByte() }
        fun f32(at: Int, v: Float) {
            val b = java.lang.Float.floatToIntBits(v)
            p[at] = b.toByte(); p[at + 1] = (b ushr 8).toByte()
            p[at + 2] = (b ushr 16).toByte(); p[at + 3] = (b ushr 24).toByte()
        }
        i16(2, gyroX); i16(4, gyroY); i16(6, gyroZ)
        f32(8, hgX); f32(12, hgY); f32(16, hgZ)
        return p
    }

    /**
     * `[0xD0][PadCalStatusData 40 B]` pad-calibration status frame (#1600
     * phase 5).  [timeUs] defaults to a fresh value per frame, as the flight
     * computer's micros() would be; the fields left out stay 0.
     */
    public fun padCalStatusFrame(
        calState: Int = 0,
        calProgress: Int = 0,
        calGravityMg: Int = 0,
        flags: Int = 0,
        satsTracked: Int = 0,
        satsNoEph: Int = 0,
        ionoSource: Int = 0,
        ionoGpsDay: Int = 0,
        timeUs: Long = ++padCalTimeUs * 1_000_000L,
    ): ByteArray {
        val p = ByteArray(1 + PadCalStatus.SIZE)
        p[0] = 0xD0.toByte()
        fun u16(at: Int, v: Int) { p[at] = v.toByte(); p[at + 1] = (v ushr 8).toByte() }
        for (i in 0 until 4) p[1 + i] = (timeUs ushr (8 * i)).toByte()
        p[1 + 4] = calState.toByte()
        p[1 + 5] = calProgress.toByte()
        u16(1 + 6, calGravityMg)
        p[1 + 8] = satsTracked.toByte()
        p[1 + 9] = satsNoEph.toByte()
        p[1 + 14] = ionoSource.toByte()
        p[1 + 15] = flags.toByte()
        u16(1 + 16, ionoGpsDay)
        return p
    }

    private var padCalTimeUs = 0L

    /**
     * `[0xD1][AccelCalStatusData 40 B]` six-face accelerometer calibration
     * status (#1629), and AccelCalHighGStatus's 74 B after it when [highG] is
     * given (114 in all).  [faceState] is the raw ACC_FACE_* value (0 idle,
     * 1 measuring, 2 done, 3 failed); the fields left out stay 0.
     */
    public fun accelCalStatusFrame(
        flags: Int = 0,
        faceState: Int = 0,
        offset: List<Float> = listOf(0f, 0f, 0f),
        faceMean: List<Float> = listOf(0f, 0f, 0f),
        faceSd: List<Float> = listOf(0f, 0f, 0f),
        faceN: Int = 0,
        highG: AccelCalStatus.HighG? = null,
    ): ByteArray {
        val p = ByteArray(1 + if (highG != null) AccelCalStatus.HIGH_G_SIZE else AccelCalStatus.SIZE)
        p[0] = 0xD1.toByte()
        p[1] = flags.toByte()
        p[2] = faceState.toByte()
        for (i in 0 until 3) {
            writeF32(p, 3 + 4 * i, offset[i])
            writeF32(p, 15 + 4 * i, faceMean[i])
            writeF32(p, 27 + 4 * i, faceSd[i])
        }
        p[39] = faceN.toByte()
        p[40] = (faceN ushr 8).toByte()
        // [0xD1][AccelCalStatusData 40 B][AccelCalHighGStatus 74 B]
        if (highG != null) {
            for (i in 0 until 3) {
                writeF32(p, 41 + 4 * i, highG.faceMean[i])
                writeF32(p, 53 + 4 * i, highG.faceSd[i])
            }
            p[65] = highG.flags.toByte()
            p[66] = highG.biasSource.toByte()
            for (i in 0 until 9) writeF32(p, 67 + 4 * i, highG.matrix[i])
            for (i in 0 until 3) writeF32(p, 103 + 4 * i, highG.bias[i])
        }
        return p
    }

    /** `[0xAA][start f32][step f32][n u8][rssi i8 × n]` scan-result frame. */
    public fun scanFrame(startMhz: Float, stepKhz: Float, rssiDbm: List<Int>): ByteArray {
        val out = ByteArray(10 + rssiDbm.size)
        out[0] = 0xAA.toByte()
        writeF32(out, 1, startMhz)
        writeF32(out, 5, stepKhz)
        out[9] = rssiDbm.size.toByte()
        for ((i, r) in rssiDbm.withIndex()) out[10 + i] = r.toByte()
        return out
    }

    private fun writeF32(out: ByteArray, at: Int, v: Float) {
        val bits = v.toRawBits()
        out[at] = bits.toByte()
        out[at + 1] = (bits ushr 8).toByte()
        out[at + 2] = (bits ushr 16).toByte()
        out[at + 3] = (bits ushr 24).toByte()
    }

    // ── Command handling ─────────────────────────────────────────────────

    /** [configJson] with `lts` added when this firmware reports [txSlots]. */
    private fun configWithSlots(): String? {
        val json = configJson ?: return null
        val slots = txSlots ?: return json
        return json.trimEnd().removeSuffix("}") + ",\"lts\":$slots}"
    }

    private fun handleCommand(cmd: Int, payload: ByteArray) {
        when (cmd) {
            BleCommandId.REQUEST_CONFIG -> scope.launch {
                if (configReplyDelayMs > 0) delay(configReplyDelayMs)
                configWithSlots()?.let { emitTelemetryJson(it) }
                configPyroJson?.let { emitTelemetryJson(it) }
                configPyroLimJson?.let { emitTelemetryJson(it) }
                configIdentityJson?.let { emitTelemetryJson(it) }
                fcIdentityJson?.let { emitTelemetryJson(it) }
                if (pushEchoWithConfig) emitGuidEcho()
            }

            BleCommandId.FILE_LIST -> {
                val page = payload.firstOrNull()?.toInt()?.and(0xFF) ?: 0
                stagedFileOpsRead = fileListPageJson(page).encodeToByteArray()
            }

            BleCommandId.FILE_DOWNLOAD -> serveDownload(payload.decodeToString())

            BleCommandId.FLIGHT_STABILIZATION_POINT -> handleFlightStabilizationPoint(payload)

            BleCommandId.SET_FOCUS_ROCKET_BS ->
                focusPins += (payload.firstOrNull()?.toInt()?.and(0xFF) ?: 0)

            // The base station saves the link mode ("hopdis"), so every later
            // readback reports it. Without this, the next readback (cmd 82's,
            // for one) put a fixed-channel picker back to hopping.
            BleCommandId.HOP_DISABLE_BS -> if (payload.isNotEmpty()) {
                val disabled = payload[0].toInt() != 0
                configJson = configJson?.replace(
                    Regex("\"lhd\":(true|false)"), "\"lhd\":$disabled",
                )
            }

            // Frequency (f32) first, transmit power (i8) last.
            BleCommandId.LORA_CONFIG -> loraMoveMs?.takeIf { payload.size == 11 }?.let { took ->
                val mhz = Float.fromBits((0..3).fold(0) { v, i -> v or ((payload[i].toInt() and 0xFF) shl (8 * i)) })
                scope.launch {
                    delay(took)
                    configJson = configJson
                        ?.replace(Regex("\"lf\":[\\d.]+"), "\"lf\":$mhz")
                        ?.replace(Regex("\"lpw\":-?\\d+"), "\"lpw\":${payload[10].toInt()}")
                    configWithSlots()?.let { emitTelemetryJson(it) }
                }
            }

            // The base station takes the hopping power (RAM only), reports it
            // as a pick, and sends its current config (sendCurrentConfig).
            // Firmware without "lhp" does not know the command.
            BleCommandId.HOP_TX_POWER_BS -> if (payload.isNotEmpty() && configJson?.contains("\"lhp\"") == true) {
                val dbm = payload[0].toInt()
                configJson = configJson
                    ?.replace(Regex("\"lhp\":-?\\d+"), "\"lhp\":$dbm")
                    ?.replace(Regex("\"lhpa\":(true|false)"), "\"lhpa\":false")
                scope.launch { configWithSlots()?.let { emitTelemetryJson(it) } }
            }

            // The base station saves it and sends its current config
            // (setTxSlotsEnabled + sendCurrentConfig).
            BleCommandId.SET_TX_SLOTS_BS -> if (txSlots != null && payload.isNotEmpty()) {
                txSlots = payload[0].toInt() != 0
                scope.launch {
                    configWithSlots()?.let { emitTelemetryJson(it) }
                    configIdentityJson?.let { emitTelemetryJson(it) }
                }
            }

            BleCommandId.MAG_CAL_START_OC -> scope.launch {
                for (frame in magCalLadder) {
                    if (magCalFrameDelayMs > 0) delay(magCalFrameDelayMs)
                    emitFileOpsFrame(frame)
                }
            }

            BleCommandId.FREQ_SCAN_BS -> scope.launch {
                if (scanReplyDelayMs > 0) delay(scanReplyDelayMs)
                scanResponse?.let { emitFileOpsFrame(it) }
            }

            BleCommandId.POWER_TOGGLE -> powerToggleReplyDelayMs?.let { ms ->
                scope.launch {
                    if (ms > 0) delay(ms)
                    emitTelemetry(pwrPinOn = true)
                }
            }

            BleCommandId.PYRO_CONFIG -> if (pyroConfigEcho) {
                val (pyro, lim) = pyroReadbackJson(payload)
                configPyroJson = pyro
                configPyroLimJson = lim
                scope.launch {
                    emitTelemetryJson(pyro)
                    lim?.let { emitTelemetryJson(it) }
                }
            }

            BleCommandId.ACC_CAL_READ -> accelCal?.let { answerAccelCal(it) }

            BleCommandId.ACC_CAL_APPLY -> accelCal?.let { board ->
                if (payload.size < 12) return
                val b = LeBuffer(payload)
                val o = List(3) { b.f32() }
                board.offset = if (o.all { it == 0f }) null else o
                answerAccelCal(board)
            }

            // An older flight computer, or an older out computer that does not
            // relay 80, sends nothing for it.
            BleCommandId.HG_CAL_APPLY -> accelCal?.takeIf { it.knowsHighG }?.let { board ->
                if (payload.size < HighGCalApply.PAYLOAD_LENGTH) return
                val b = LeBuffer(payload)
                val op = b.u8()
                val m = List(9) { b.f32() }
                val bias = List(3) { b.f32() }
                if (op == HighGCalApply.OP_STORE) {
                    board.hgMatrix = m
                    board.hgBias = bias
                    board.hgBiasSource = HighGBiasSource.SIX_FACES.raw
                } else {
                    board.hgMatrix = null   // the bias stays, as the flight computer keeps it
                }
                answerAccelCal(board)
            }

            else -> Unit
        }
    }

    private fun answerAccelCal(board: AccelCalBoard) {
        val frame = board.frame(this)
        scope.launch { emitFileOpsFrame(frame) }
    }

    private fun handleFlightStabilizationPoint(payload: ByteArray) {
        if (!respondToFlightStabilizationPoint) return
        if (payload.size < 20) return
        val b = LeBuffer(payload)
        val lat = b.f64()
        val lon = b.f64()
        val alt = b.f32()
        // The FC bumps seq on EVERY processed cmd 28, accept or reject.
        echoSeq += 1
        echoLastRc = flightStabilizationRc
        if (flightStabilizationRc == 1) {   // GUID_RC_ACCEPTED
            echoStatus = 1       // GUID_TGT_GEO_ACTIVE
            // The wire echo is f32-rounded (ulp ~0.4 m — see FlightStabilizationTargetEcho).
            echoLat = lat.toFloat().toDouble()
            echoLon = lon.toFloat().toDouble()
            echoAltM = alt.toInt()
        }
        scope.launch {
            if (echoReplyDelayMs > 0) delay(echoReplyDelayMs)
            emitGuidEcho()
        }
    }

    private fun emitGuidEcho() {
        emitTelemetryJson(
            """{"type":"guid_target","seq":$echoSeq,"st":$echoStatus,"rc":$echoLastRc,""" +
                """"lat":$echoLat,"lon":$echoLon,"alt":$echoAltM}""",
        )
    }

    private fun fileListPageJson(page: Int): String {
        val slice = deviceFiles.drop(page * FILES_PER_PAGE).take(FILES_PER_PAGE)
        return slice.joinToString(prefix = "[", postfix = "]", separator = ",") {
            """{"name":"${it.name}","size":${it.size}}"""
        }
    }

    private fun serveDownload(name: String) {
        val file = deviceFiles.firstOrNull { it.name == name }
        val script = downloadScript
        scope.launch {
            if (script.firstChunkDelayMs > 0) delay(script.firstChunkDelayMs)
            if (file == null) {
                // Unknown file: the firmware aborts the transfer (#526).
                emitFileTransferFrame(chunkFrame(0, ByteArray(0), FLAG_EOF or FLAG_ABORT))
                return@launch
            }
            val chunks = file.bytes.toList().chunked(script.chunkSize).map { it.toByteArray() }
            var offset = 0L
            for ((i, chunk) in chunks.withIndex()) {
                script.stallAfterChunks?.let { if (i >= it) return@launch }  // wedged forever
                script.abortAfterChunks?.let {
                    if (i >= it) {
                        if (script.interChunkDelayMs > 0) delay(script.interChunkDelayMs)
                        emitFileTransferFrame(
                            chunkFrame(offset, ByteArray(0), FLAG_EOF or FLAG_ABORT),
                        )
                        return@launch
                    }
                }
                if (i > 0 && script.interChunkDelayMs > 0) delay(script.interChunkDelayMs)
                if (script.dropChunkIndex == i) {
                    offset += chunk.size   // lost in transit; later offsets stay truthful
                    continue
                }
                val isLast = i == chunks.lastIndex
                val flags = if (isLast && !script.legacyNoEof) FLAG_EOF else 0
                val offField = if (script.scrambleOffsets) 0L else offset
                emitFileTransferFrame(chunkFrame(offField, chunk, flags))
                offset += chunk.size
            }
            if (script.duplicateEof && !script.legacyNoEof) {
                emitFileTransferFrame(chunkFrame(offset, ByteArray(0), FLAG_EOF))
            }
        }
    }

    // ── Nested types / canned data ───────────────────────────────────────

    /**
     * The six-face calibration's state on the modeled flight computer: what
     * 76 and 80 store and every 0xD1 answer reports.  The last face window is
     * not modeled (its numbers are 0); tests that measure faces script those
     * frames themselves.
     */
    public class AccelCalBoard(
        /** The low-g offset in NVS, m/s²; null when none is stored. */
        public var offset: List<Float>? = null,
        /** The high-g alignment M in NVS, row-major; null when none is stored. */
        public var hgMatrix: List<Float>? = null,
        /** The high-g bias in use, b, m/s²; null when none is stored. */
        public var hgBias: List<Float>? = null,
        /** HG_BIAS_SRC_*: what wrote [hgBias]. */
        public var hgBiasSource: Int = HighGBiasSource.NONE.raw,
        /**
         * False: an older flight computer, or a new one behind an older out
         * computer — 80 goes unanswered and every frame is the low-g's 40 bytes.
         */
        public var knowsHighG: Boolean = true,
    ) {
        internal fun frame(fw: FakeFirmware): ByteArray {
            val o = offset
            val m = hgMatrix
            val b = hgBias
            val highG = if (!knowsHighG) {
                null
            } else {
                AccelCalStatus.HighG(
                    faceMean = listOf(0f, 0f, 0f),
                    faceSd = listOf(0f, 0f, 0f),
                    flags = (if (m != null) AccelCalStatus.HighG.FLAG_STORED or AccelCalStatus.HighG.FLAG_APPLIED else 0) or
                        (if (b != null) AccelCalStatus.HighG.FLAG_BIAS else 0),
                    biasSource = hgBiasSource,
                    matrix = m ?: HighGCalApply.IDENTITY,
                    bias = b ?: HighGCalApply.ZERO_BIAS,
                )
            }
            return fw.accelCalStatusFrame(
                flags = if (o != null) AccelCalStatus.FLAG_STORED or AccelCalStatus.FLAG_APPLIED else 0,
                offset = o ?: listOf(0f, 0f, 0f),
                highG = highG,
            )
        }
    }

    /** One on-device file; [reportedSize] overrides the list's "size" field. */
    public class FakeFile(
        public val name: String,
        public val bytes: ByteArray,
        public val reportedSize: Long? = null,
    ) {
        public val size: Long get() = reportedSize ?: bytes.size.toLong()
    }

    /**
     * cmd-4 serving script.  All failure modes compose with the chunking:
     *  - [dropChunkIndex]: that chunk is never sent (lost in transit);
     *  - [duplicateEof]: a second zero-length EOF frame follows the last chunk;
     *  - [abortAfterChunks]: after N data chunks, an EOF|ABORT frame (#526);
     *  - [legacyNoEof]: no EOF flag ever — the client's stall timer completes;
     *  - [stallAfterChunks]: transfer wedges after N chunks, never resumes;
     *  - [scrambleOffsets]: every offset field is 0 — pins the client's
     *    append-in-ARRIVAL-order behavior (offsets are never used).
     */
    public data class DownloadScript(
        val chunkSize: Int = 100,
        val firstChunkDelayMs: Long = 0,
        val interChunkDelayMs: Long = 0,
        val dropChunkIndex: Int? = null,
        val duplicateEof: Boolean = false,
        val abortAfterChunks: Int? = null,
        val legacyNoEof: Boolean = false,
        val stallAfterChunks: Int? = null,
        val scrambleOffsets: Boolean = false,
    )

    public companion object {
        public const val FILES_PER_PAGE: Int = 5
        public const val FLAG_EOF: Int = 0x01
        public const val FLAG_ABORT: Int = 0x02

        public const val DEFAULT_CONFIG_JSON: String =
            """{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,""" +
                """"kp":0.08,"ki":0.005,"kd":0.003,"pmn":-10.0,"pmx":10.0,""" +
                """"sen":true,"gs":true,"ac":false,"rdly":0,"rmspd":0.0,"rcap":60.0,"kpang":2.0,""" +
                """"iwind":40.0,"ge":false,"camt":2,"irate":1920,"lf":915.0,"lsf":8,""" +
                """"lbw":250.0,"lcr":5,"lpw":17,"lhd":false,"lhdw":400,"ltxd":false}"""

        public const val DEFAULT_CONFIG_PYRO_JSON: String =
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":1,""" +
                """"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0}"""

        /**
         * The readback the out computer builds from a cmd-34 payload
         * (PyroConfigFrame, 76 B; a shorter one zero-filled), as the flight
         * computer's ("src":"fc"): config_pyro, and config_pyro_lim for the
         * channels in an ascent mode, or null when none is.  Each ascent
         * value is what the channel flies, a "not given" 0 read as the
         * rocket reads it (PyroConfigGate.h): "p<n>te", "p<n>h", "p<n>c",
         * then delay until's "p<n>ut" (0 = off) and "p<n>um" (s, 2 decimals).
         */
        public fun pyroReadbackJson(payload: ByteArray): Pair<String, String?> {
            val f = LeBuffer(payload.copyOf(PYRO_CONFIG_FRAME_BYTES))
            val en = BooleanArray(4)
            val mode = IntArray(4)
            val value = FloatArray(4)
            for (i in 0 until 4) {
                en[i] = f.u8() != 0
                mode[i] = f.u8()
                value[i] = f.f32()
            }
            val tilt = IntArray(4) { f.u8() }
            val ever = IntArray(4) { f.u8() }
            val height = FloatArray(4) { f.f32() }
            val climb = FloatArray(4) { f.f32() }
            val untilTilt = IntArray(4) { f.u8() }
            val untilMaxMs = IntArray(4) { f.u16() }
            // The firmware's printf, which goes by the value's exact binary digits.
            fun fmt(v: Float, decimals: Int) =
                BigDecimal(v.toDouble()).setScale(decimals, RoundingMode.HALF_EVEN).toPlainString()
            val pyro = StringBuilder("{\"type\":\"config_pyro\"")
            val lim = StringBuilder("{\"type\":\"config_pyro_lim\"")
            var anyAscent = false
            for (i in 0 until 4) {
                val n = i + 1
                val ascent = PyroTriggerRule.isAscent(mode[i])
                pyro.append(",\"p${n}e\":${en[i]},\"p${n}m\":${mode[i]}")
                pyro.append(",\"p${n}v\":${fmt(value[i], if (ascent) 2 else 1)}")
                if (!ascent) continue
                anyAscent = true
                pyro.append(",\"p${n}t\":${tilt[i]}")
                val te = if (ever[i] != 0) ever[i] else tilt[i]
                val h = if (height[i] != 0f) height[i] else PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M
                val c = if (climb[i] != 0f) climb[i] else PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS
                lim.append(",\"p${n}te\":$te,\"p${n}h\":${fmt(h, 1)},\"p${n}c\":${fmt(c, 1)}")
                lim.append(",\"p${n}ut\":${untilTilt[i]},\"p${n}um\":${fmt(untilMaxMs[i] * 0.001f, 2)}")
            }
            pyro.append(",\"src\":\"fc\",\"fnv\":true}")
            lim.append(",\"src\":\"fc\"}")
            return pyro.toString() to (if (anyAscent) lim.toString() else null)
        }

        /** PyroConfigFrame's size: 24 B of channels, the 4 tilts when it
         *  fires, then PyroAscentLimitsData's 48 B. */
        private const val PYRO_CONFIG_FRAME_BYTES = 76

        public const val DEFAULT_IDENTITY_JSON: String =
            """{"type":"config_identity","uid":"a1b2c3d4","un":"Atlas","nid":1,"rid":3,""" +
                """"dt":"R","fw":"abc1234+20260722-0900"}"""
    }
}
