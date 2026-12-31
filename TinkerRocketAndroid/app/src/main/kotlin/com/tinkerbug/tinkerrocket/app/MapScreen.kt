package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.offset
import androidx.compose.foundation.layout.padding
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.MyLocation
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.Density
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import com.tinkerbug.tinkerrocket.app.theme.TrColors
import com.tinkerbug.tinkerrocket.app.theme.TrMapIconButton
import com.tinkerbug.tinkerrocket.app.theme.TrMapPlate
import com.tinkerbug.tinkerrocket.app.theme.TrSpacing
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.maps.TileProxyServer
import com.tinkerbug.tinkerrocket.maps.MapLayer
import com.tinkerbug.tinkerrocket.maps.OfflineRegion
import com.tinkerbug.tinkerrocket.maps.TileSource
import com.tinkerbug.tinkerrocket.session.AgeGrade
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DriftPredictionText
import com.tinkerbug.tinkerrocket.session.LandingPredictor
import com.tinkerbug.tinkerrocket.session.LandingPrediction
import com.tinkerbug.tinkerrocket.session.LandingSnapshotSource
import com.tinkerbug.tinkerrocket.session.LastValidRocketFix
import com.tinkerbug.tinkerrocket.session.PinnedRow
import com.tinkerbug.tinkerrocket.session.RocketKey
import com.tinkerbug.tinkerrocket.session.RocketMapPin
import com.tinkerbug.tinkerrocket.session.RocketPlateText
import com.tinkerbug.tinkerrocket.session.SavedLanding
import com.tinkerbug.tinkerrocket.session.UnitSystem
import kotlinx.coroutines.delay
import org.maplibre.android.MapLibre
import org.maplibre.android.camera.CameraUpdate
import org.maplibre.android.camera.CameraUpdateFactory
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.geometry.LatLngBounds
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.expressions.Expression
import org.maplibre.android.style.layers.CircleLayer
import org.maplibre.android.style.layers.FillLayer
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.PropertyFactory.circleColor
import org.maplibre.android.style.layers.PropertyFactory.circleRadius
import org.maplibre.android.style.layers.PropertyFactory.circleSortKey
import org.maplibre.android.style.layers.PropertyFactory.circleStrokeColor
import org.maplibre.android.style.layers.PropertyFactory.circleStrokeWidth
import org.maplibre.android.style.layers.PropertyFactory.fillColor
import org.maplibre.android.style.layers.PropertyFactory.fillOpacity
import org.maplibre.android.style.layers.PropertyFactory.lineColor
import org.maplibre.android.style.layers.PropertyFactory.lineDasharray
import org.maplibre.android.style.layers.PropertyFactory.lineWidth
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.geojson.Feature
import org.maplibre.geojson.FeatureCollection
import org.maplibre.geojson.Geometry
import org.maplibre.geojson.LineString
import org.maplibre.geojson.Point
import org.maplibre.geojson.Polygon
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import java.util.Locale

/**
 * Rocket map — Phase 6 S2 spike shape, kept as the RocketMapView slot.
 * MapLibre raster-only over the localhost tile proxy: the style's tile
 * template points at 127.0.0.1 so every tile ride-throughs the offline
 * cache (view online once → renders offline forever).
 *
 * The two behaviors the spike exists to prove:
 *  - style swap = FULL style reload → every overlay layer must be
 *    re-installed in the setStyle callback (nothing survives the swap);
 *  - camera-reason gating: a REASON_API_GESTURE move breaks follow mode,
 *    programmatic recenter does not.
 *
 * #140: the marker reads the LATCHED lastValidRocketFix, never per-frame
 * telemetry lat/lon — after landing, frames stop carrying fresh GPS and a
 * per-frame read would blank the marker.
 */
@Composable
fun MapScreen(
    proxy: TileProxyServer,
    session: DeviceSession?,
    /** What it shows, kept by the caller while another page covers the map ([rememberMapLayer]). */
    layer: MapLayer,
    units: UnitSystem,
    predictor: LandingPredictor? = null,
    phoneLocation: PhoneLocationManager? = null,
    /** True when the build carries a Map Tiles API key (AppContainer). */
    googleAvailable: Boolean = false,
    /** Opens the offline-areas manager from the basemap menu (iOS parity). */
    onManageOffline: (() -> Unit)? = null,
    /** The saved landings to draw ([com.tinkerbug.tinkerrocket.session.LandingLog]); empty hides them. */
    savedLandings: List<SavedLanding> = emptyList(),
    /** Move the map here once (a Saved Landings row); stops following the rocket. */
    centerRequest: MapCenterRequest? = null,
    /**
     * #1676: one pin per rocket on the dashboard ([rememberRocketMapPins]),
     * named, the followed one red. Null (no fleet, e.g. Saved Landings): the
     * followed rocket's fix alone, unlabeled, as before.
     */
    rocketPins: List<RocketMapPin>? = null,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    // Phone dot runs with the map (ref-counted manager).
    if (phoneLocation != null) {
        AskForLocation(phoneLocation)
        androidx.compose.runtime.DisposableEffect(Unit) {
            phoneLocation.start()
            onDispose { phoneLocation.stop() }
        }
    }
    val context = LocalContext.current

    val latchedFix by (
        session?.lastValidRocketFix
            ?: kotlinx.coroutines.flow.MutableStateFlow(null)
        ).collectAsState()
    val focusRocketId by (
        session?.focusRocketId
            ?: kotlinx.coroutines.flow.MutableStateFlow<Int?>(null)
        ).collectAsState()
    // #1042: on a base-station link the marker is the FOCUSED rocket — a fix
    // latched for another rocket must not be drawn as it (a direct rocket link
    // has one rocket and no focus, so it passes through).
    val fix = latchedFix?.takeIf { session?.isBaseStation != true || it.rocketId == focusRocketId }
    val pins = rocketPins ?: fix?.let { f ->
        listOf(
            RocketMapPin(
                key = RocketKey(0, 0), latitude = f.latitude, longitude = f.longitude,
                title = "", numSats = f.numSats, fixEpochMillis = f.fixEpochMillis, focused = true,
            ),
        )
    }.orEmpty()
    val prediction by (
        predictor?.prediction
            ?: kotlinx.coroutines.flow.MutableStateFlow<LandingPrediction?>(null)
        ).collectAsState()
    val phoneFix by (
        phoneLocation?.location
            ?: kotlinx.coroutines.flow.MutableStateFlow(null)
        ).collectAsState()

    // Basemap-decision (plan §8 #2): USGS raster = DEFAULT + the only
    // offline/cacheable path; OpenFreeMap Liberty (keyless vector, ODbL)
    // and Google Satellite (Map Tiles API, key'd builds) are the
    // online-only options.  One state, not a source + an openFreeMap flag:
    // the picker is a list of five, and a flag beside an enum can express
    // combinations that aren't on it.
    val basemap = layer.basemap(googleAvailable)
    var googleAttribution by remember { mutableStateOf<String?>(null) }
    var follow by remember { mutableStateOf(true) }

    // The map handle once ready; state so recomposition sees it.
    var mapRef by remember { mutableStateOf<MapLibreMap?>(null) }
    // Bumped on every camera move, so the pin labels (Compose, placed through
    // the map's projection) follow a pan or zoom.
    var cameraTick by remember { mutableStateOf(0) }

    // #1615: MapLibre's setup runs in the view's own remember, since the view
    // is what needs it.  On its own it was a remember returning Unit (lint
    // RememberReturnType); an effect instead would run after the view exists.
    val mapView = remember {
        MapLibre.getInstance(context)
        // MapLibre fails requests FAST when the OS reports offline — it
        // never dials, so the (always-reachable) localhost proxy would go
        // blank in airplane mode.  Force "connected": every source URL is
        // loopback, and the PROXY owns real offline semantics (cache hit →
        // tile, upstream fail → hatch placeholder).  Found in the S2 spike.
        MapLibre.setConnected(true)
        MapView(context).apply {
            onCreate(null)
            getMapAsync { map ->
                map.addOnCameraMoveStartedListener { reason ->
                    // Gesture pans break follow; API/animation moves don't.
                    if (reason == MapLibreMap.OnCameraMoveStartedListener.REASON_API_GESTURE) {
                        follow = false
                    }
                }
                map.addOnCameraMoveListener { cameraTick++ }
                map.addOnCameraIdleListener { cameraTick++ }
                mapRef = map
            }
        }
    }

    DisposableEffect(Unit) {
        mapView.onStart()
        mapView.onResume()
        onDispose {
            mapView.onPause()
            mapView.onStop()
            mapView.onDestroy()
        }
    }

    // Style install/swap: a swap is a FULL reload — overlays are re-added in
    // the callback every time (the layer-reinstall pattern the spike proves).
    LaunchedEffect(mapRef, basemap, tr) {
        val map = mapRef ?: return@LaunchedEffect
        val raster = basemap.tileSource
        val builder = if (raster == null) {
            Style.Builder().fromUri(OPENFREEMAP_STYLE_URI)
        } else {
            Style.Builder().fromJson(rasterStyleJson(proxy, raster))
        }
        map.setStyle(builder) { style ->
            if (raster != null && !raster.cacheable) {
                // Online-only source: MapLibre's native Cache-Control parser
                // reads only max-age/must-revalidate, so the proxy's
                // no-store alone would NOT keep tiles out of the on-disk
                // ambient cache — volatile is the per-source "never
                // persist" switch.  The ambient cache is also disabled
                // app-wide in AppContainer; this is defense in depth.
                style.getSource("usgs")?.isVolatile = true
            }
            installSavedLandingLayers(style, savedLandings, tr)
            installPredictionLayers(style, prediction, tr)
            installPhoneDot(style, phoneFix, tr)
            installRocketMarker(style, pins, tr)
            cameraTick++
        }
    }

    // Saved landings track the log (and the panel's switch).
    LaunchedEffect(mapRef, savedLandings) {
        val style = mapRef?.style ?: return@LaunchedEffect
        updateSavedLandingSources(style, savedLandings)
    }

    // A Saved Landings row: show that landing and stop following the rocket,
    // so its next fix does not pan away (Recenter resumes).
    LaunchedEffect(mapRef, centerRequest) {
        val map = mapRef ?: return@LaunchedEffect
        val c = centerRequest ?: return@LaunchedEffect
        follow = false
        map.animateCamera(CameraUpdateFactory.newLatLngZoom(LatLng(c.lat, c.lon), 16.0))
    }

    // Prediction overlays track re-predictions (diff-based source updates).
    LaunchedEffect(mapRef, prediction) {
        val style = mapRef?.style ?: return@LaunchedEffect
        updatePredictionSources(style, prediction)
    }

    // Phone dot tracks the fused location.
    LaunchedEffect(mapRef, phoneFix) {
        val f = phoneFix ?: return@LaunchedEffect
        mapRef?.style?.getSourceAs<GeoJsonSource>(PHONE_SOURCE)
            ?.setGeoJson(Feature.fromGeometry(Point.fromLngLat(f.lon, f.lat)))
    }

    // Pins track the fixes (diff-based: update the source, don't rebuild the
    // style).
    LaunchedEffect(mapRef, pins) {
        val style = mapRef?.style ?: return@LaunchedEffect
        style.getSourceAs<GeoJsonSource>(ROCKET_SOURCE)?.setGeoJson(rocketPinFeatures(pins))
        cameraTick++
    }

    // Follow tracks the followed rocket's fix.
    LaunchedEffect(mapRef, fix) {
        val map = mapRef ?: return@LaunchedEffect
        val f = fix ?: return@LaunchedEffect
        if (follow) {
            // First latch with the camera still at world zoom → zoom in;
            // afterwards track position only, preserving the user's zoom.
            if (map.cameraPosition.zoom < 10.0) {
                map.animateCamera(
                    CameraUpdateFactory.newLatLngZoom(LatLng(f.latitude, f.longitude), 15.0),
                )
            } else {
                map.animateCamera(CameraUpdateFactory.newLatLng(LatLng(f.latitude, f.longitude)))
            }
        }
    }

    Box(Modifier.fillMaxSize()) {
        AndroidView(factory = { mapView }, modifier = Modifier.fillMaxSize())

        // #1676: each pin's name and fix age beside it. iOS shows them in the
        // pin's callout on a tap; Android has no callouts (the marker facts
        // are a plate since #1068), so the label is always shown. A MapLibre
        // text layer would need a glyph server, which offline fields lack.
        mapRef?.let { map -> RocketPinLabels(map, pins, cameraTick) }

        // Under each other, clear of the controls at the top right.
        MapPlates(Modifier.align(Alignment.TopStart).padding(TrSpacing.rowSpacing).padding(end = 52.dp)) {
            // Prediction staleness badge (top-left): color-graded so a frozen
            // prediction can't read as live; ticks once a second.
            prediction?.let { p ->
                var nowMs by remember { mutableStateOf(System.currentTimeMillis()) }
                LaunchedEffect(p) {
                    while (true) {
                        nowMs = System.currentTimeMillis()
                        delay(1000)
                    }
                }
                val ageS = max(0L, (nowMs - p.sampleAtMs) / 1000)
                val color = if (p.snapshotSource == LandingSnapshotSource.LATCHED) tr.statusWarn
                else ageColor(ageS * 1000, session?.focusedPadGapMs ?: 0)
                TrMapPlate {
                    Column(Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                        Text(
                            "⚑ " + DriftPredictionText.title(p.uncertaintyMeters, units),
                            style = MaterialTheme.typography.labelMedium,
                            color = color,
                        )
                        DriftPredictionText.lines(
                            ageS, landed = p.snapshotSource == LandingSnapshotSource.LATCHED,
                            rough = p.isRough, winds = p.hasWinds,
                        ).forEach { Text(it, style = MaterialTheme.typography.labelSmall) }
                    }
                }
            }

            // #1068: the marker's own facts, always visible: a marker frozen on a
            // fix from four minutes ago must not look like a live one on the
            // screen used to walk to a rocket.
            fix?.let { f ->
                RocketPlate(
                    pins.firstOrNull { it.focused }?.title, f, phoneFix?.let { it.lat to it.lon }, units,
                    padGapMs = { session?.focusedPadGapMs ?: 0 },
                )
            }
        }

        // #1092 item 3: the OFFLINE pill, iOS MapView.swift:403. Bottom-end so
        // it cannot collide with the staleness badge (top-start) or the basemap
        // controls (top-end). Renders nothing while online.
        OfflinePill(
            Modifier.align(Alignment.BottomEnd).padding(TrSpacing.rowSpacing),
        )

        // Floating controls, iOS MapView.swift arrangement: source menu over
        // recenter, top-trailing, each a 44dp glyph on a plate.
        Column(
            Modifier.align(Alignment.TopEnd).padding(TrSpacing.rowSpacing),
            verticalArrangement = Arrangement.spacedBy(TrSpacing.rowSpacing),
        ) {
            BasemapMenuButton(
                selected = basemap,
                options = Basemap.options(googleAvailable),
                onSelect = { layer.pick(it.key) },
                onManageOffline = onManageOffline,
            )
            // Only while follow is broken — recentering while already
            // following is a no-op, and iOS's always-visible button is the
            // divergence this keeps (see the parity ledger).
            if (!follow) {
                TrMapIconButton(
                    icon = Icons.Filled.MyLocation,
                    contentDescription = "Recenter on the rocket",
                    tint = TrTheme.colors.mapControl,
                    onClick = {
                        follow = true
                        val f = fix
                        val map = mapRef
                        if (f != null && map != null) {
                            map.animateCamera(
                                CameraUpdateFactory.newLatLngZoom(
                                    LatLng(f.latitude, f.longitude),
                                    15.0,
                                ),
                            )
                        }
                    },
                )
            }
        }

        // Active source + attribution (iOS bottom-leading plate).  The source
        // name lives HERE, not on the button that changes it: this plate is
        // already the most readable thing on the screen, and it frees the
        // control up top to be a 44dp glyph like its iOS twin.
        TrMapPlate(Modifier.align(Alignment.BottomStart).padding(TrSpacing.rowSpacing)) {
            Column(Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                Text(
                    basemap.label,
                    style = MaterialTheme.typography.labelMedium,
                    fontWeight = FontWeight.Bold,
                )
                Text(
                    basemap.attribution(googleAttribution),
                    fontSize = 9.sp,
                    lineHeight = 12.sp,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }

    // Map Tiles display policy wants the live copyright string alongside the
    // Google name; the proxy memoizes it.  Keep retrying while the source is
    // active — a first fetch racing a slow createSession must not pin the
    // static fallback for the whole session.  Cancelled on source switch.
    LaunchedEffect(basemap) {
        while (basemap == Basemap.GOOGLE_SATELLITE && googleAttribution == null) {
            googleAttribution = fetchGoogleAttribution(proxy)
            if (googleAttribution == null) kotlinx.coroutines.delay(10_000)
        }
    }

    // First camera: the rocket's latched fix when we already have one, else
    // the PHONE — the map is opened on the pad, before the rocket has a fix,
    // and opening on the whole planet when the phone knows exactly where it
    // is helps nobody.  Fires on the first fix of either kind (a cold GPS
    // lands well after the map does), once only, and never against a user
    // who has already panned (`follow` clears on gesture).  A rocket fix
    // arriving later still takes the camera — that's the follow effect above,
    // which pans at the zoom the user is on.
    var initialCentered by remember { mutableStateOf(false) }
    LaunchedEffect(mapRef, fix, phoneFix) {
        val map = mapRef ?: return@LaunchedEffect
        if (initialCentered || !follow) return@LaunchedEffect
        val target = fix?.let { LatLng(it.latitude, it.longitude) }
            ?: phoneFix?.let { LatLng(it.lat, it.lon) }
            ?: return@LaunchedEffect
        map.moveCamera(CameraUpdateFactory.newLatLngZoom(target, 15.0))
        initialCentered = true
    }
    // Offline with no fix at all: the saved area, until there is one.
    val savedArea by layer.area.collectAsState()
    LaunchedEffect(mapRef, savedArea) {
        val map = mapRef ?: return@LaunchedEffect
        val area = savedArea ?: return@LaunchedEffect
        if (!initialCentered && follow) map.moveCamera(area.camera())
    }
}

/** The whole of a saved area, for a map that opens on it. */
internal fun OfflineRegion.camera(): CameraUpdate = spec.bbox.let { b ->
    CameraUpdateFactory.newLatLngBounds(LatLngBounds.from(b.latMax, b.lonMax, b.latMin, b.lonMin), 0)
}

/** Live Google copyright via the proxy's memoized /meta route. */
internal suspend fun fetchGoogleAttribution(proxy: TileProxyServer): String? =
    kotlinx.coroutines.withContext(kotlinx.coroutines.Dispatchers.IO) {
        runCatching {
            val conn = java.net.URL(
                "http://127.0.0.1:${proxy.port}/meta/googleSatellite/attribution",
            ).openConnection() as java.net.HttpURLConnection
            conn.connectTimeout = 5_000
            conn.readTimeout = 10_000
            try {
                if (conn.responseCode == 200) {
                    conn.inputStream.readBytes().decodeToString()
                } else {
                    null
                }
            } finally {
                conn.disconnect()
            }
        }.getOrNull()
    }

private const val ROCKET_SOURCE = "rocket-src"
private const val ROCKET_LAYER = "rocket-layer"

/** Raster style over the proxy; background matches the hatch placeholder. */
/**
 * #ededed in the background layer is NOT an unconverted Material value: it is
 * iOS's placeholder substrate, UIColor(white: 0.93) at
 * Maps/Offline/CachingTileOverlay.swift:27, and 0.93 * 255 = 237 = 0xED.
 *
 * It must not become a surface token.  All three surfaces invert in dark mode,
 * while iOS renders this same grey in both appearances -- tokenising it would
 * paint the map void pure black wherever tiles are missing.  The same literal
 * appears in DriftCastScreen and OfflineMapsScreen for the same reason.
 */
internal fun rasterStyleJson(proxy: TileProxyServer, source: TileSource): String = """
{
  "version": 8,
  "sources": {
    "usgs": {
      "type": "raster",
      "tiles": ["${proxy.templateFor(source)}"],
      "tileSize": 256,
      "maxzoom": ${source.maxZoom}
    }
  },
  "layers": [
    {"id": "bg", "type": "background", "paint": {"background-color": "#ededed"}},
    {"id": "usgs", "type": "raster", "source": "usgs"}
  ]
}
"""

private const val PRED_PIN_SOURCE = "pred-pin-src"
private const val PRED_PIN_LAYER = "pred-pin-layer"
private const val PRED_TRACK_SOURCE = "pred-track-src"
private const val PRED_TRACK_LAYER = "pred-track-layer"
private const val PRED_UNCERT_SOURCE = "pred-uncert-src"
private const val PRED_UNCERT_LAYER = "pred-uncert-layer"

/**
 * Prediction overlays (#156/#191), iOS renderer colors: green pin, dashed
 * green descent track ("this is a prediction"), near-transparent green
 * uncertainty disc.  Order: disc under track under pin; the rocket marker
 * is installed after these so it stays on top.
 */
private fun installPredictionLayers(style: Style, prediction: LandingPrediction?, c: TrColors) {
    style.addSource(GeoJsonSource(PRED_UNCERT_SOURCE))
    style.addSource(GeoJsonSource(PRED_TRACK_SOURCE))
    style.addSource(GeoJsonSource(PRED_PIN_SOURCE))
    style.addLayer(
        FillLayer(PRED_UNCERT_LAYER, PRED_UNCERT_SOURCE)
            .withProperties(fillColor(c.landingSite.toArgb()), fillOpacity(0.12f)),
    )
    style.addLayer(
        LineLayer(PRED_TRACK_LAYER, PRED_TRACK_SOURCE).withProperties(
            lineColor(c.landingSite.toArgb()),
            lineWidth(2.5f),
            lineDasharray(arrayOf(2f, 2f)),
        ),
    )
    style.addLayer(
        CircleLayer(PRED_PIN_LAYER, PRED_PIN_SOURCE).withProperties(
            circleRadius(8f),
            circleColor(c.landingSite.toArgb()),
            circleStrokeWidth(2.5f),
            // The white ring stays literal on every marker in this file: it is
            // chrome for contrast against aerial imagery, which does not theme.
            // iOS never sets it either -- MKMarkerAnnotationView draws its own
            // white balloon outline and the app assigns only markerTintColor
            // (MapView.swift:157-161).  A surface token would go black in dark
            // mode and erase the markers over dark terrain.
            circleStrokeColor("#FFFFFF"),
        ),
    )
    updatePredictionSources(style, prediction)
}

private fun updatePredictionSources(style: Style, prediction: LandingPrediction?) {
    val shapes = predictionShapes(prediction)
    style.getSourceAs<GeoJsonSource>(PRED_PIN_SOURCE)?.setGeoJson(shapes.pin)
    style.getSourceAs<GeoJsonSource>(PRED_TRACK_SOURCE)?.setGeoJson(shapes.track)
    style.getSourceAs<GeoJsonSource>(PRED_UNCERT_SOURCE)?.setGeoJson(shapes.circle)
}

/** What the three prediction layers draw. */
internal class PredictionShapes(val pin: FeatureCollection, val track: FeatureCollection, val circle: FeatureCollection)

/**
 * The shapes of [p]. One it does not have is empty, not left out: a source
 * keeps what it was last given, so the pin of the rocket followed before, or
 * the circle of a prediction that had one, would stay on the map.
 */
internal fun predictionShapes(p: LandingPrediction?): PredictionShapes {
    fun one(g: Geometry?) = FeatureCollection.fromFeatures(listOfNotNull(g?.let { Feature.fromGeometry(it) }))
    return PredictionShapes(
        pin = one(p?.let { Point.fromLngLat(it.landingLon, it.landingLat) }),
        track = one(
            p?.descentTrack?.takeIf { it.size >= 2 }
                ?.let { track -> LineString.fromLngLats(track.map { Point.fromLngLat(it.lon, it.lat) }) },
        ),
        circle = one(
            p?.takeIf { it.uncertaintyMeters > 0 }
                ?.let { uncertaintyPolygon(it.landingLat, it.landingLon, it.uncertaintyMeters) },
        ),
    )
}

/** Small-angle circle polygon, fine for the ≤km radii the model produces. */
private fun uncertaintyPolygon(lat: Double, lon: Double, radiusM: Double, points: Int = 64): Polygon {
    val dLat = radiusM / 111_320.0
    val dLon = radiusM / (111_320.0 * max(0.01, cos(Math.toRadians(lat))))
    val ring = (0..points).map { i ->
        val a = 2.0 * Math.PI * i / points
        Point.fromLngLat(lon + dLon * sin(a), lat + dLat * cos(a))
    }
    return Polygon.fromLngLats(listOf(ring))
}

private const val SAVED_CIRCLE_SOURCE = "saved-circle-src"
private const val SAVED_CIRCLE_LAYER = "saved-circle-layer"
private const val SAVED_HEARD_SOURCE = "saved-heard-src"
private const val SAVED_HEARD_LAYER = "saved-heard-layer"
private const val SAVED_PRED_SOURCE = "saved-pred-src"
private const val SAVED_PRED_LAYER = "saved-pred-layer"

/**
 * Saved landings (LandingLog), in the saved-landing purple so they never read
 * as the live rocket (red) or the live prediction (green): a ring where the
 * rocket was last heard, a filled pin at the last prediction, and its circle.
 * Installed under the live prediction and the rocket marker.
 */
private fun installSavedLandingLayers(style: Style, landings: List<SavedLanding>, c: TrColors) {
    style.addSource(GeoJsonSource(SAVED_CIRCLE_SOURCE))
    style.addSource(GeoJsonSource(SAVED_HEARD_SOURCE))
    style.addSource(GeoJsonSource(SAVED_PRED_SOURCE))
    style.addLayer(
        FillLayer(SAVED_CIRCLE_LAYER, SAVED_CIRCLE_SOURCE)
            .withProperties(fillColor(c.savedLanding.toArgb()), fillOpacity(0.10f)),
    )
    style.addLayer(
        CircleLayer(SAVED_HEARD_LAYER, SAVED_HEARD_SOURCE).withProperties(
            circleRadius(7f),
            circleColor("#FFFFFF"),
            circleStrokeWidth(3.5f),
            circleStrokeColor(c.savedLanding.toArgb()),
        ),
    )
    style.addLayer(
        CircleLayer(SAVED_PRED_LAYER, SAVED_PRED_SOURCE).withProperties(
            circleRadius(8f),
            circleColor(c.savedLanding.toArgb()),
            circleStrokeWidth(2.5f),
            circleStrokeColor("#FFFFFF"),
        ),
    )
    updateSavedLandingSources(style, landings)
}

private fun updateSavedLandingSources(style: Style, landings: List<SavedLanding>) {
    style.getSourceAs<GeoJsonSource>(SAVED_HEARD_SOURCE)?.setGeoJson(
        FeatureCollection.fromFeatures(
            landings.mapNotNull { l ->
                l.lastPosition?.let { Feature.fromGeometry(Point.fromLngLat(it.longitude, it.latitude)) }
            },
        ),
    )
    style.getSourceAs<GeoJsonSource>(SAVED_PRED_SOURCE)?.setGeoJson(
        FeatureCollection.fromFeatures(
            landings.mapNotNull { l ->
                l.prediction?.let { Feature.fromGeometry(Point.fromLngLat(it.longitude, it.latitude)) }
            },
        ),
    )
    style.getSourceAs<GeoJsonSource>(SAVED_CIRCLE_SOURCE)?.setGeoJson(
        FeatureCollection.fromFeatures(
            landings.mapNotNull { l ->
                l.prediction?.takeIf { it.radiusM > 0 }?.let {
                    Feature.fromGeometry(uncertaintyPolygon(it.latitude, it.longitude, it.radiusM))
                }
            },
        ),
    )
}

private const val PHONE_SOURCE = "phone-src"
private const val PHONE_LAYER = "phone-layer"

/** Blue phone-position dot (the operator), under the rocket marker. */
private fun installPhoneDot(style: Style, fix: PhoneLocationManager.PhoneFix?, c: TrColors) {
    val src = GeoJsonSource(PHONE_SOURCE)
    fix?.let { src.setGeoJson(Feature.fromGeometry(Point.fromLngLat(it.lon, it.lat))) }
    style.addSource(src)
    style.addLayer(
        CircleLayer(PHONE_LAYER, PHONE_SOURCE).withProperties(
            circleRadius(7f),
            circleColor(c.userLocation.toArgb()),
            circleStrokeWidth(2.5f),
            circleStrokeColor("#FFFFFF"),
        ),
    )
}

/**
 * The plates at the top left, under each other. Their text stops growing at 1.35
 * times the normal size: larger, the two cover the rocket in the middle of the map.
 */
@Composable
internal fun MapPlates(modifier: Modifier = Modifier, content: @Composable ColumnScope.() -> Unit) {
    val density = LocalDensity.current
    CompositionLocalProvider(LocalDensity provides Density(density.density, minOf(density.fontScale, 1.35f))) {
        Column(modifier, verticalArrangement = Arrangement.spacedBy(6.dp), content = content)
    }
}

/** [AgeGrade] in the theme's colors, for both plates. */
@Composable
private fun ageColor(ageMs: Long, padGapMs: Long): Color = when (AgeGrade.of(ageMs, padGapMs)) {
    AgeGrade.FRESH -> TrTheme.colors.statusOk
    AgeGrade.AGING -> TrTheme.colors.statusMarginal
    AgeGrade.OLD -> TrTheme.colors.statusBad
}

/**
 * The followed rocket's last fix in words, to walk to and to read out over the
 * radio (#2157 `T06-S7`). A tap copies or shares the position.
 */
@Composable
internal fun RocketPlate(
    name: String?,
    fix: LastValidRocketFix,
    phone: Pair<Double, Double>?,
    units: UnitSystem,
    /** The spacing the rocket keeps between frames right now; read again on every tick. */
    padGapMs: () -> Long = { 0 },
) {
    var nowMs by remember { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(fix) {
        while (true) {
            nowMs = System.currentTimeMillis()
            delay(1000)
        }
    }
    var open by remember { mutableStateOf(false) }
    val position = RocketPlateText.position(fix)
    val actions = positionActions()
    val ageMs = max(0L, nowMs - fix.fixEpochMillis)
    TrMapPlate(onClick = { open = true }) {
        Column(Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
            if (!name.isNullOrEmpty()) {
                Text(name, style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.Bold)
            }
            Text(
                "⌖ " + RocketPlateText.lastFix(ageMs, fix.numSats),
                style = MaterialTheme.typography.labelMedium,
                // The prediction badge's grading: a stale marker cannot read as live.
                color = ageColor(ageMs, padGapMs()),
            )
            if (phone != null) {
                Text(
                    RocketPlateText.away(PinnedRow.Away.between(phone, fix), units),
                    style = MaterialTheme.typography.labelLarge,
                )
            }
            Text(position, style = MaterialTheme.typography.labelSmall.copy(fontFamily = FontFamily.Monospace))
        }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            DropdownMenuItem(text = { Text("Copy position") }, onClick = { open = false; actions.copy(position) })
            DropdownMenuItem(text = { Text("Share position") }, onClick = { open = false; actions.share(position) })
        }
    }
}

/**
 * #1068: iOS's `formatAge` — bare seconds under a minute, M:SS above. Avoids
 * the "0:05" noise of a longer formatter on fresh fixes, where seconds are the
 * only thing that matters.
 */
private fun formatFixAge(seconds: Long): String =
    if (seconds < 60) "${seconds}s" else String.format(Locale.ROOT, "%d:%02d", seconds / 60, seconds % 60)

/**
 * #1676: the pins for [fleet]'s dashboard rockets, the one [session]
 * follows highlighted (iOS `MapView.rocketPins(now:)`).  A hidden one too: Hide
 * takes a row away, and the pin is how the rocket is found.
 */
@Composable
fun rememberRocketMapPins(
    fleet: com.tinkerbug.tinkerrocket.session.FleetManager<DeviceSession>,
    session: DeviceSession?,
): List<RocketMapPin> {
    val devices by fleet.devices.collectAsState()
    // A board that dropped keeps its pin, as it keeps its row.
    val lost by fleet.lostLinks.collectAsState()
    val roster by remember(devices, lost) {
        com.tinkerbug.tinkerrocket.session.FleetDashboard.rosterFlow(devices.values, fleet.knownDevices, lost)
    }.collectAsState(
        initial = remember(devices, lost) {
            com.tinkerbug.tinkerrocket.session.RocketRoster.build(
                devices.values, fleet.knownDevices.devices.value, lost,
            )
        },
    )
    val foregroundId by fleet.foregroundBSID.collectAsState()
    val fixes by fleet.lastValidRocketFixes.collectAsState()
    val identity by (
        session?.identity
            ?: kotlinx.coroutines.flow.MutableStateFlow(com.tinkerbug.tinkerrocket.session.DeviceIdentity())
        ).collectAsState()
    val focus by (session?.focusRocketId ?: kotlinx.coroutines.flow.MutableStateFlow<Int?>(null)).collectAsState()
    val dash = com.tinkerbug.tinkerrocket.session.FleetDashboard
    val heldId by fleet.heldId.collectAsState()
    val station = dash.shownBaseStation(devices.values, foregroundId, lost, heldId)
    val focused = session?.let {
        com.tinkerbug.tinkerrocket.session.RocketMapPins.focusedKey(
            it.isBaseStation, identity.networkId, identity.rocketId, focus,
        )
    }
    return com.tinkerbug.tinkerrocket.session.RocketMapPins.build(dash.scoped(roster, station), fixes, focused)
}

/**
 * One point per pin, the followed one last and with the higher sort key so it
 * draws on top (iOS `zPriority`), each carrying whether it is the followed one.
 */
private fun rocketPinFeatures(pins: List<RocketMapPin>): FeatureCollection =
    FeatureCollection.fromFeatures(
        pins.sortedBy { it.focused }.map { pin ->
            Feature.fromGeometry(Point.fromLngLat(pin.longitude, pin.latitude)).apply {
                addBooleanProperty(PIN_FOCUSED, pin.focused)
                addNumberProperty(PIN_Z, if (pin.focused) 1 else 0)
            }
        },
    )

/** Followed rocket red, the others orange (iOS `RocketMapView.style`). */
private fun installRocketMarker(style: Style, pins: List<RocketMapPin>, c: TrColors) {
    style.addSource(GeoJsonSource(ROCKET_SOURCE, rocketPinFeatures(pins)))
    style.addLayer(
        CircleLayer(ROCKET_LAYER, ROCKET_SOURCE).withProperties(
            circleRadius(9f),
            circleColor(
                Expression.switchCase(
                    Expression.get(PIN_FOCUSED),
                    Expression.color(c.rocketMarker.toArgb()),
                    Expression.color(c.rocketMarkerOther.toArgb()),
                ),
            ),
            circleSortKey(Expression.get(PIN_Z)),
            circleStrokeWidth(2.5f),
            circleStrokeColor("#FFFFFF"),
        ),
    )
}

private const val PIN_FOCUSED = "focused"
private const val PIN_Z = "z"

/**
 * The name and fix age of each titled pin, on a plate just right of it. Placed
 * through the map's projection; [cameraTick] is read so a pan or zoom moves
 * them. The age ticks once a second and is graded like the marker plate, so a
 * pin frozen on an old fix cannot read as live.
 */
@Composable
@Suppress("UNUSED_PARAMETER") // cameraTick: a new value recomposes, which re-projects
private fun RocketPinLabels(map: MapLibreMap, pins: List<RocketMapPin>, cameraTick: Int) {
    val titled = pins.filter { it.title.isNotEmpty() }
    if (titled.isEmpty()) return
    val tr = TrTheme.colors
    var nowMs by remember { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(Unit) {
        while (true) {
            nowMs = System.currentTimeMillis()
            delay(1000)
        }
    }
    val density = androidx.compose.ui.platform.LocalDensity.current
    val gapPx = with(density) { 14.dp.roundToPx() }
    val halfPlatePx = with(density) { 12.dp.roundToPx() }
    for (pin in titled.sortedBy { it.focused }) {
        val pt = map.projection.toScreenLocation(LatLng(pin.latitude, pin.longitude))
        val ageS = max(0L, (nowMs - pin.fixEpochMillis) / 1000)
        TrMapPlate(
            Modifier.offset { androidx.compose.ui.unit.IntOffset(pt.x.toInt() + gapPx, pt.y.toInt() - halfPlatePx) },
        ) {
            Text(
                androidx.compose.ui.text.buildAnnotatedString {
                    withStyle(androidx.compose.ui.text.SpanStyle(fontWeight = if (pin.focused) FontWeight.Bold else FontWeight.Medium)) {
                        append(pin.title)
                    }
                    withStyle(
                        androidx.compose.ui.text.SpanStyle(
                            color = when {
                                ageS < 5 -> tr.statusOk
                                ageS < 30 -> tr.statusMarginal
                                else -> tr.statusBad
                            },
                        ),
                    ) { append(" · ${formatFixAge(ageS)}") }
                },
                style = MaterialTheme.typography.labelMedium,
                modifier = Modifier.padding(horizontal = 6.dp, vertical = 3.dp),
            )
        }
    }
}
