package com.tinkerbug.tinkerrocket.session

/**
 * What one rocket's map pin shows (iOS `RocketMapPin`, #1676 item 4). Three
 * rockets on one base station get one each, keyed so the map can move a pin
 * rather than redraw it.
 */
public data class RocketMapPin(
    val key: RocketKey,
    val latitude: Double,
    val longitude: Double,
    /** The rocket's name, as its dashboard section shows it; empty draws no label. */
    val title: String,
    val numSats: Int,
    /** When the fix was latched (epoch millis), for the age on its label. */
    val fixEpochMillis: Long,
    /** The rocket this link follows: drawn red and on top; the others orange. */
    val focused: Boolean,
)

public object RocketMapPins {

    /**
     * A pin for every rocket on the dashboard that has a latched fix, titled
     * with its name; the one this screen's link follows is highlighted (iOS
     * `RocketMapView.rocketPins(for:fixes:focused:subtitle:)`). Read from the
     * fleet's fix cache, filtered to the dashboard's own keys: the cache also
     * holds entries recorded under network 0 before an identity readback,
     * which must not draw a second pin.
     */
    public fun build(
        subjects: List<RocketSubject>,
        fixes: Map<RocketKey, LastValidRocketFix>,
        focused: RocketKey?,
    ): List<RocketMapPin> = subjects.mapNotNull { subject ->
        val key = subject.key ?: return@mapNotNull null
        val fix = fixes[key] ?: return@mapNotNull null
        RocketMapPin(
            key = key,
            latitude = fix.latitude,
            longitude = fix.longitude,
            title = subject.name,
            numSats = fix.numSats,
            fixEpochMillis = fix.fixEpochMillis,
            focused = key == focused,
        )
    }

    /**
     * The rocket a link's map highlights (iOS `rocketPins(now:)`): on a base
     * station, the rocket it follows; on a direct link, the rocket itself
     * once its readback gives it an ID.
     */
    public fun focusedKey(
        isBaseStation: Boolean,
        networkId: Int,
        rocketId: Int,
        focusRocketId: Int?,
    ): RocketKey? = if (isBaseStation) {
        focusRocketId?.let { RocketKey(networkId, it) }
    } else {
        rocketId.takeIf { it > 0 }?.let { RocketKey(networkId, it) }
    }
}
