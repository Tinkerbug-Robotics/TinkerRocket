package com.tinkerbug.tinkerrocket.protocol

/**
 * PadContextGnss (#2054, PCX_GNSS = kind 10 of MSG_PAD_CONTEXT 0x9E): which
 * GNSS receiver and firmware this flight flew, written 5 s after launch by
 * firmware from 2026-12-13 on. Port of iOS `PadContextGnss`; layout pinned in
 * RocketComputerTypes.h (a 41-byte body).
 *
 * The live fc_identity carries the receiver MODEL ("fc_gnss") but no firmware
 * version, a dead link at download leaves even the model empty, and it names
 * the receiver fitted then, which may not be the one that flew.
 * `version` is the PX1105R/PX100's SkyTraq string ("3.6.0 1.7.33 230831");
 * empty where the receiver reports none or there is no receiver (type NONE).
 *
 * NOTE: the version does NOT tell `fw_cocom_e5weak_v2.bin` from its base (both
 * report "3.6.0 1.7.33") — a provenance stamp (model + base version + build
 * date), not image verification.
 */
public data class PadContextGnss(
    val gnssType: Int,
    val version: String,
) {
    /**
     * The receiver model behind [gnssType], mirroring firmware `gnssTypeName()`
     * (RocketComputerTypes.h). null for NONE or a type this app predates, so an
     * unknown receiver never shows a made-up name.
     */
    val modelName: String? get() = when (gnssType) {
        1 -> "u-blox"
        2 -> "mosaic-G5"
        3 -> "LC86G"
        4 -> "gnss-sdr-dev"
        5 -> "PX1105R"
        else -> null
    }

    /** The receiver's firmware version string, or null when it reported none. */
    val firmwareVersion: String? get() = version.ifEmpty { null }

    /**
     * What the flight summary calls the receiver: its model, "none" when the
     * flight computer had no receiver running, or its type number for one this
     * app predates. Never null, so the record always answers for the flight
     * and the receiver fitted at download never stands in for it.
     */
    val summaryName: String get() = modelName ?: if (gnssType == 0) "none" else "unknown (type $gnssType)"

    public companion object {
        public const val KIND: Int = 10    // RocketComputerTypes.h PCX_GNSS
        private const val HEADER_LEN = 7   // PadContextHeader: uint32 time_us + kind + part + parts
        private const val BODY_LEN = 41    // uint8 gnss_type + char version[40]

        /**
         * The record that speaks for the flight, of all in its log: the last
         * that names a receiver, else the last. A flight computer that restarts
         * in flight writes another, which can say none: after a crash some
         * receivers are left out, and after any restart the receiver may not be
         * up yet.
         */
        public fun flown(records: List<PadContextGnss>): PadContextGnss? =
            records.lastOrNull { it.gnssType != 0 } ?: records.lastOrNull()

        /**
         * Decodes a MSG_PAD_CONTEXT (0x9E) payload, or null unless it is a
         * well-formed PCX_GNSS record (right kind byte, full body present).
         */
        public fun decode(payload: ByteArray): PadContextGnss? {
            if (payload.size < HEADER_LEN + BODY_LEN) return null
            if ((payload[4].toInt() and 0xFF) != KIND) return null   // PadContextHeader.kind
            val gnssType = payload[HEADER_LEN].toInt() and 0xFF      // body offset 0 (payload offset 7)
            val verStart = HEADER_LEN + 1
            val verEnd = HEADER_LEN + BODY_LEN                       // exclusive: version[40]
            var end = verStart
            while (end < verEnd && payload[end] != 0.toByte()) end++
            return PadContextGnss(gnssType = gnssType, version = String(payload, verStart, end - verStart, Charsets.UTF_8))
        }
    }
}
