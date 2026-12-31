package com.tinkerbug.tinkerrocket.maps

import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * What a map opens on: the layer the user picked last, on any map, or with no
 * connection the saved map of where they are.  Port of iOS MapLayer.swift;
 * shared cases: tests_cpp/fixtures/app_behavior/map_layer.json.
 *
 * @property source key of the layer to show, [picked] unless a saved map takes over.
 * @property area the saved area to center on, while nothing else says where to look.
 */
public data class MapOpening(val source: String, val area: OfflineRegion? = null) {
    public companion object {
        /**
         * @param picked key of the layer picked last; also of one that has no [TileSource].
         * @param place what the map is about, the rocket or the phone, as latitude and
         *   longitude; null while neither has a fix.
         */
        public fun of(
            picked: String,
            online: Boolean,
            place: Pair<Double, Double>?,
            areas: List<OfflineRegion>,
        ): MapOpening {
            if (online) return MapOpening(picked)
            val usable = areas.filter { it.tileSource != null }.sortedByDescending { it.savedAtMs }
            if (place == null) {
                return usable.firstOrNull()?.let { MapOpening(it.source, it) } ?: MapOpening(picked)
            }
            val here = usable.filter { it.spec.covers(place.first, place.second) }.map { it.source }
            // Nothing saved here: another layer would be as empty as this one.
            return MapOpening(if (picked in here) picked else here.firstOrNull() ?: picked)
        }
    }
}

/**
 * The layer of one map that is on screen (iOS `MapLayer`).
 *
 * @param picked key of the layer picked last.
 * @param keep stores a pick, for every map.
 */
public class MapLayer(private var picked: String, private val keep: (String) -> Unit) {
    private val _source = MutableStateFlow(picked)
    public val source: StateFlow<String> = _source.asStateFlow()

    private val _area = MutableStateFlow<OfflineRegion?>(null)

    /** The saved area the map centers on: offline, with no fix to go by. */
    public val area: StateFlow<OfflineRegion?> = _area.asStateFlow()

    private var place: Pair<Double, Double>? = null

    /**
     * Set by a pick, and once a saved map took over: a weak signal that comes
     * and goes must not swap the map under the user.
     */
    private var settled = false

    /** The user's pick, kept for every map. */
    public fun pick(source: String) {
        settled = true
        picked = source
        keep(source)
        _source.value = source
    }

    /** What the map goes by; [place] keeps the last one known. */
    public fun update(online: Boolean, areas: List<OfflineRegion>, place: Pair<Double, Double>?) {
        this.place = place ?: this.place
        if (settled) return
        val opening = MapOpening.of(picked, online, this.place, areas)
        // With no fix yet the layer can still change once there is one.
        settled = this.place != null && opening.source != picked
        _source.value = opening.source
        _area.value = opening.area
    }
}
