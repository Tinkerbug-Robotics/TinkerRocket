package com.tinkerbug.tinkerrocket.maps

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull

/** The cases both apps share, in map_layer.json, and what one map does over a visit. iOS twin: MapLayerTests. */
class MapLayerTest {

    private val file = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("map_layer.json").readText(),
    ).jsonObject

    private fun cases(key: String) = file.getValue(key).jsonArray.map { it.jsonObject }
    private fun JsonObject.text(key: String) = getValue(key).jsonPrimitive.contentOrNull

    /** Any layer that cannot be saved. */
    private fun key(name: String?) = if (name == "online") "googleSatellite" else name!!

    private fun area(o: JsonObject) = area(
        o.text("name")!!, o.text("source")!!, o.getValue("lat").jsonPrimitive.double,
        o.getValue("lon").jsonPrimitive.double, o.getValue("km").jsonPrimitive.double, o.getValue("saved").jsonPrimitive.int,
    )

    private fun area(name: String, source: String, lat: Double, lon: Double, km: Double = 5.0, saved: Int = 1) = OfflineRegion(
        name = name, lat = lat, lon = lon, radiusMeters = km * 1000, minZoom = 10, maxZoom = 16,
        source = source, tileCount = 1, bytes = 1, savedAtMs = saved * 1000L,
    )

    @Test
    fun whatAMapOpensOn() {
        val cases = cases("opens")
        assertEquals(11, cases.size, "the file lost its cases")
        cases.forEach { one ->
            val place = one.getValue("place").takeIf { it != JsonNull }?.jsonArray?.map { it.jsonPrimitive.double }
            val opening = MapOpening.of(
                key(one.text("picked")), one.getValue("online").jsonPrimitive.boolean,
                place?.let { it[0] to it[1] }, one.getValue("areas").jsonArray.map { area(it.jsonObject) },
            )
            assertEquals(key(one.text("shows")), opening.source, one.text("name"))
            assertEquals(one.text("center"), opening.area?.name, one.text("name"))
        }
    }

    @Test
    fun theWords() {
        cases("missing").forEach {
            val (failed, tiles) = it.getValue("failed").jsonPrimitive.int to it.getValue("tiles").jsonPrimitive.int
            assertEquals(it.text("text"), OfflineAreaText.missing(failed, tiles))
        }
        val texts = file.getValue("texts").jsonObject
        assertEquals(texts.text("getMissing"), OfflineAreaText.GET_MISSING)
        assertEquals(texts.text("failed"), OfflineAreaText.FAILED)
    }

    private val here = 40.0 to -105.0
    private val pad = area("Pad", "usgsTopo", 40.0, -105.0)

    @Test
    fun aSavedMapThatTookOver_staysForTheVisit_andIsNotThePick() {
        val kept = mutableListOf<String>()
        val layer = MapLayer("googleSatellite") { kept += it }
        layer.update(online = true, listOf(pad), here)
        assertEquals("googleSatellite", layer.source.value)
        layer.update(online = false, listOf(pad), here)
        assertEquals("usgsTopo", layer.source.value)
        layer.update(online = true, listOf(pad), here)
        assertEquals("usgsTopo", layer.source.value, "one bar that comes and goes")
        assertEquals(emptyList(), kept)
    }

    @Test
    fun aPickIsKept_andNothingSwapsItAfterThat() {
        val kept = mutableListOf<String>()
        val layer = MapLayer("usgsImagery") { kept += it }
        layer.pick("googleSatellite")
        layer.update(online = false, listOf(pad), here)
        assertEquals("googleSatellite", layer.source.value)
        assertEquals(listOf("googleSatellite"), kept)
    }

    /** The phone's fix comes after the map is up. */
    @Test
    fun theFixDecides_onceThereIsOne() {
        val layer = MapLayer("googleSatellite") {}
        layer.update(online = false, listOf(pad), null)
        assertEquals("usgsTopo" to pad, layer.source.value to layer.area.value)
        layer.update(online = false, listOf(pad), 41.0 to -105.0)
        assertEquals("googleSatellite", layer.source.value, "nothing is saved here")
        assertNull(layer.area.value)
        layer.update(online = false, listOf(pad), null)
        assertEquals("googleSatellite", layer.source.value, "a fix that is gone still says where the map is")
    }
}
