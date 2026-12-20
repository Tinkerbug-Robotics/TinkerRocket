package com.tinkerbug.tinkerrocket.protocol

/**
 * How GNSS feeds the raw-GNSS filter's state: the flight computer's
 * RawNavStatusData (RAW_NAV_STATUS_MSG), once a second on the ground, which
 * the out computer forwards on file_ops behind 0xD5.  The GNSS page's
 * Navigation Filter card (GnssReadout.navFilterRows).  Wire layout mirrors
 * RawNavStatusData in RocketComputerTypes.h.  iOS twin: RawNavStatus.
 *
 * Wire (20 bytes, little-endian, packed):
 *   [0..3] u32 time_us   [4] u8 flags (RNS_*: bit 0 running, 1 an epoch
 *   applied in the last 2 s, 2 the heading not yet set)
 *   [5] u8 used_pr  [6] u8 rejected_pr  [7] u8 used_rr  [8] u8 rejected_rr
 *   [9] u8 reserved
 *   [10..11] u16 pos_sigma_cm  [12..13] u16 vel_sigma_mmps  [14..15] u16 hdg_sigma_cdeg
 *   [16..17] u16 pr_resid_cm  [18..19] u16 rr_resid_mmps (0xFFFF: none fused)
 */
public data class RawNavStatus(
    val timeUs: Long,
    val flags: Int,
    val usedRanges: Int,
    val refusedRanges: Int,
    val usedDopplers: Int,
    val refusedDopplers: Int,
    /** Metres, m/s and degrees, 1-sigma. */
    val positionSigmaM: Double,
    val velocitySigmaMps: Double,
    val headingSigmaDeg: Double,
    /** null when the epoch fused none of that kind. */
    val rangeResidualM: Double?,
    val dopplerResidualMps: Double?,
) {
    val running: Boolean get() = flags and FLAG_RUNNING != 0
    val aided: Boolean get() = flags and FLAG_AIDED != 0
    val headingUnset: Boolean get() = flags and FLAG_HEADING_UNSET != 0

    public companion object {
        public const val MARKER: Int = 0xD5
        public const val SIZE: Int = 20
        public const val FLAG_RUNNING: Int = 0x01
        public const val FLAG_AIDED: Int = 0x02
        public const val FLAG_HEADING_UNSET: Int = 0x04
        public const val NO_RESIDUAL: Int = 0xFFFF

        /** The payload after the 0xD5 marker; null when it is short. */
        public fun decode(payload: ByteArray): RawNavStatus? {
            if (payload.size < SIZE) return null
            val b = LeBuffer(payload)
            val timeUs = b.u32()
            val flags = b.u8()
            val usedPr = b.u8()
            val rejPr = b.u8()
            val usedRr = b.u8()
            val rejRr = b.u8()
            b.u8()   // reserved
            val pos = b.u16()
            val vel = b.u16()
            val hdg = b.u16()
            val pr = b.u16()
            val rr = b.u16()
            return RawNavStatus(
                timeUs = timeUs, flags = flags,
                usedRanges = usedPr, refusedRanges = rejPr,
                usedDopplers = usedRr, refusedDopplers = rejRr,
                positionSigmaM = pos / 100.0,
                velocitySigmaMps = vel / 1000.0,
                headingSigmaDeg = hdg / 100.0,
                rangeResidualM = if (pr == NO_RESIDUAL) null else pr / 100.0,
                dopplerResidualMps = if (rr == NO_RESIDUAL) null else rr / 1000.0,
            )
        }
    }
}
