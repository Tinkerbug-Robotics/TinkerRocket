package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig

/**
 * How the LoRa region stands, and what to do about it: the card at the top of
 * Settings › Radio Link › Region (#2157 `GAP-U22`).  The iOS twin is
 * RegionStatus.swift, with the same words; both are checked against
 * tests_cpp/fixtures/app_behavior/region_status.json.
 */
public data class RegionStatus(
    val title: String,
    val detail: String,
    /** Orange: the radio is off somewhere, or two regions are in use. */
    val warns: Boolean,
) {
    /**
     * What one board reports of its region.  Only for one that reports a
     * region at all, so not for firmware from before regions.
     */
    public data class Board(
        /** The region in force ("lrg"), [LoraRegion.NONE] for no region yet. */
        val region: Int,
        /** "lrh": why it sends nothing although it has a region. */
        val held: Int? = null,
        /** Its own fix lies in none of the regions ("lrf" 0).  A rocket only. */
        val isOutside: Boolean = false,
        /** LoRa Telemetry is switched off ("ltxd").  A rocket only. */
        val isSwitchedOff: Boolean = false,
    ) {
        public companion object {
            /** Null for a board that reports no region. */
            public fun of(config: RocketConfig?, isRocket: Boolean): Board? {
                val region = config?.loraRegion ?: return null
                return Board(
                    region, config.loraRegionHeld,
                    isOutside = isRocket && config.loraRegionFix == 0,
                    isSwitchedOff = isRocket && config.loraTxDisabled == true,
                )
            }
        }
    }

    public companion object {
        public const val OFF: String = "The radio is off"
        private const val PICK_BELOW = "You can also pick one below."

        /**
         * [heard]: the region of the rocket that the base station heard last
         * ("lrr"), for one that is not connected itself; 0 or null: none said.
         * Null where no connected board reports a region.
         */
        public fun of(station: Board?, rocket: Board?, heard: Int?): RegionStatus? {
            val mine = station ?: rocket ?: return null
            val none = LoraRegion.NONE

            // No region: that board sends nothing.
            if (station?.region == none || rocket?.region == none) {
                val detail = when {
                    rocket?.region == none && rocket.isOutside ->
                        "The rocket's position is in none of the regions this app knows. Pick one below."
                    station?.region == none && rocket?.region == none ->
                        "The base station and the rocket have no region yet. They get one from this phone's location. " +
                            PICK_BELOW
                    station?.region == none ->
                        "The base station has no region yet. It gets one from this phone's location. $PICK_BELOW"
                    else ->
                        "The rocket has no region yet. It gets one when its GNSS finds its position," +
                            " or from this phone's location. $PICK_BELOW"
                }
                return RegionStatus(OFF, detail, warns = true)
            }

            // A region, and still nothing is sent (#2030).
            for (board in listOfNotNull(station, rocket)) {
                val text = board.held?.let { heldText(it, board.region) } ?: continue
                return RegionStatus(OFF, text, warns = true)
            }

            if (station != null) {
                val other = when {
                    rocket != null && rocket.region != station.region -> "the rocket" to rocket.region
                    heard != null && heard != none && heard != station.region -> "a rocket" to heard
                    else -> null
                }
                if (other != null) {
                    val known = LoraRegion.name(station.region) != null && LoraRegion.name(other.second) != null
                    return RegionStatus(
                        "Two regions in use",
                        "The base station uses ${name(station.region)} and ${other.first} uses ${name(other.second)}. " +
                            if (known) "Pick one region below for both." else "Update the app.",
                        warns = true,
                    )
                }
            }

            if (rocket?.isSwitchedOff == true) {
                val words = LoraDot.SwitchedOff.detail
                return RegionStatus(OFF, "${words.why} ${words.fix}", warns = true)
            }

            val inUse = LoraRegion.name(mine.region) ?: return RegionStatus(
                "Unknown region", "The radio is on, with a region that this app does not know. Update the app.",
                warns = true,
            )
            val both = station != null && (rocket != null || (heard ?: none) != none)
            val who = when {
                both -> "The base station and the rocket both use"
                station != null -> "The base station uses"
                else -> "The rocket uses"
            }
            return RegionStatus("$inUse rules", "The radio is on. $who this region.", warns = false)
        }

        private fun name(region: Int): String = LoraRegion.name(region) ?: "a region that this app does not know"

        private fun heldText(why: Int, region: Int): String? = when (why) {
            1 -> "${LoraRegion.name(region) ?: "This region"} requires listen before talk, which this radio can't do."
            2 -> "The radio's settings do not fit ${LoraRegion.name(region) ?: "this region"}." +
                " Switch the base station and the rocket off and on."
            else -> null
        }
    }
}
