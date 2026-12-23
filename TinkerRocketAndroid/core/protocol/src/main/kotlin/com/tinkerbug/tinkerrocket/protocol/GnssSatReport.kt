package com.tinkerbug.tinkerrocket.protocol

/**
 * A constellation by its UBX gnssId, in the order the GNSS page colours and
 * lists them (its colour slots, fixed, never by rank).  iOS twin:
 * GnssConstellation.
 */
public enum class GnssConstellation(public val gnssId: Int, public val letter: String, public val label: String) {
    GPS(0, "G", "GPS"),
    GALILEO(2, "E", "Galileo"),
    BEIDOU(3, "C", "BeiDou"),
    GLONASS(6, "R", "GLONASS"),
    QZSS(5, "J", "QZSS"),
    SBAS(1, "S", "SBAS"),
    NAVIC(7, "I", "NavIC");

    public companion object {
        public fun of(gnssId: Int): GnssConstellation? = entries.firstOrNull { it.gnssId == gnssId }
    }
}

/**
 * The flight computer's per-satellite record (GNSSSatData, GNSS_SAT_MSG) as
 * the out computer forwards it on file_ops behind 0xD3, at most once a
 * second: the header, then only the entries with a signal, as many as one
 * notification holds (RocketComputerTypes.h gnssSatForApp).  A u-blox fills
 * it from NAV-SAT; the PX1105R, the mosaic-G5 and the gnss-sdr-dev board from
 * their raw epochs, on the ground only (gnss_sat_from_raw.h).
 *
 * Wire (10 + 6 n bytes, little-endian, packed):
 *   [0..3] u32 time_us   [4..7] u32 itow_ms   [8] u8 num_svs   [9] u8 num_blocks n
 *   then n of: [0] u8 gnss_id (UBX)  [1] u8 sv_id  [2] u8 cno_dbhz
 *              [3] i8 elev_deg (-128: not known)  [4] u8 azim_2deg (255: not known)
 *              [5] u8 flags (GNSS_SAT_F_*: bit 0 used in the fix, bit 6 ephemeris)
 * iOS twin: GnssSatReport.
 */
public data class GnssSatReport(
    val timeUs: Long,
    val itowMs: Long,
    /** The receiver's table, searched-for satellites included. */
    val numSvs: Int,
    val sats: List<Sat>,
) {
    public data class Sat(
        val gnssId: Int,
        val svId: Int,
        val cnoDbHz: Int,
        /** Null where the record could not say (GNSS_SAT_ELEV_UNKNOWN). */
        val elevationDeg: Int?,
        /** Degrees, 0-358; null where the record could not say. */
        val azimuthDeg: Int?,
        val flags: Int,
    ) {
        val constellation: GnssConstellation? get() = GnssConstellation.of(gnssId)

        /** "G12", "E07"; "?05" for a constellation this app does not know. */
        val label: String get() = (constellation?.letter ?: "?") + svId.toString().padStart(2, '0')

        /** One satellite, whatever the app knows of its constellation. */
        val key: String get() = "$gnssId:$svId"

        val usedInFix: Boolean get() = flags and FLAG_USED != 0
    }

    public companion object {
        public const val MARKER: Int = 0xD3
        /** A raw receiver's L5-band record (GNSS_SAT_L5_MSG), the same layout; behind 0xD3 then is its L1 band. */
        public const val L5_MARKER: Int = 0xD4
        public const val HEADER_SIZE: Int = 10
        public const val ENTRY_SIZE: Int = 6
        public const val MAX_ENTRIES: Int = 32
        public const val FLAG_USED: Int = 0x01
        public const val FLAG_EPHEMERIS: Int = 0x40

        /** The payload after the 0xD3 marker; null when it is not a whole record. */
        public fun decode(payload: ByteArray): GnssSatReport? {
            if (payload.size < HEADER_SIZE) return null
            val b = LeBuffer(payload)
            val timeUs = b.u32()
            val itowMs = b.u32()
            val numSvs = b.u8()
            val n = b.u8()
            if (n > MAX_ENTRIES || payload.size < HEADER_SIZE + n * ENTRY_SIZE) return null
            val sats = List(n) {
                val gnssId = b.u8()
                val svId = b.u8()
                val cno = b.u8()
                val elev = b.i8()
                val azim = b.u8()
                val flags = b.u8()
                Sat(
                    gnssId = gnssId, svId = svId, cnoDbHz = cno,
                    elevationDeg = if (elev == -128) null else elev,
                    azimuthDeg = if (azim == 0xFF) null else azim * 2,
                    flags = flags,
                )
            }
            return GnssSatReport(timeUs, itowMs, numSvs, sats)
        }
    }
}
