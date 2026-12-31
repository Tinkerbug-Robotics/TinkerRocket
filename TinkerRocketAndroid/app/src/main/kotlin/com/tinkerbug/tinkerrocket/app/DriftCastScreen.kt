package com.tinkerbug.tinkerrocket.app

import android.content.Context
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import com.tinkerbug.tinkerrocket.app.theme.TrColors
import com.tinkerbug.tinkerrocket.maps.TileSource
import com.tinkerbug.tinkerrocket.session.FlightStabilizationResult
import com.tinkerbug.tinkerrocket.session.computeFlightStabilizationPoint
import com.tinkerbug.tinkerrocket.session.WindFetchResult
import com.tinkerbug.tinkerrocket.session.pyroMain
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.maplibre.android.camera.CameraUpdateFactory
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.layers.CircleLayer
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.PropertyFactory.circleColor
import org.maplibre.android.style.layers.PropertyFactory.circleRadius
import org.maplibre.android.style.layers.PropertyFactory.circleStrokeColor
import org.maplibre.android.style.layers.PropertyFactory.circleStrokeWidth
import org.maplibre.android.style.layers.PropertyFactory.lineColor
import org.maplibre.android.style.layers.PropertyFactory.lineDasharray
import org.maplibre.android.style.layers.PropertyFactory.lineOpacity
import org.maplibre.android.style.layers.PropertyFactory.lineWidth
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.geojson.Feature
import org.maplibre.geojson.LineString
import org.maplibre.geojson.Point
import java.util.Locale

/**
 * Reverse Drift Cast planner (iOS DriftCastView, 2D scope — the 3D
 * trajectory view trails to Phase 9): pick launch + landing points on the
 * map, enter apogee/rates, fetch winds, and compute the apogee flight stabilization
 * point with feasibility + forward verification.  The send flow (cmd 28)
 * also trails — guided flight is gated behind FIRST-GUIDED-FLIGHT anyway.
 *
 * A flight stabilization tool: opened from a rocket's Flight stabilization settings
 * (docs/plans/rockets-and-devices.md, "Drift Prediction"), seeded from that
 * rocket ([rocketId]; the active rocket when null).  Inputs persist across sessions
 * (iOS @AppStorage); valid apogee and descent-field edits write back into
 * that rocket (#191), with a same-value guard against the seed echo.
 */
@Composable
fun DriftCastScreen(
    container: AppContainer,
    onBack: () -> Unit,
    rocketId: java.util.UUID? = null,
) {
    androidx.activity.compose.BackHandler(onBack = onBack)
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val context = LocalContext.current
    val prefs = remember { context.getSharedPreferences("driftcast", Context.MODE_PRIVATE) }

    AskForLocation(container.phoneLocation)
    // Phone GPS backs Use GPS + the first-open auto-seed.
    DisposableEffect(Unit) {
        container.phoneLocation.start()
        onDispose { container.phoneLocation.stop() }
    }
    val phoneFix by container.phoneLocation.location.collectAsState()

    // #1055: every field here is numeric. Installs on a decimal-comma locale
    // persisted "55,67890" (the default-locale .format), which the parsers
    // below cannot read back — normalise on read so those users recover
    // without retyping.
    fun pref(key: String, def: String) = (prefs.getString(key, def) ?: def).replace(',', '.')
    var launchLat by remember { mutableStateOf(pref("launchLat", "")) }
    var launchLon by remember { mutableStateOf(pref("launchLon", "")) }
    var landingLat by remember { mutableStateOf(pref("landingLat", "")) }
    var landingLon by remember { mutableStateOf(pref("landingLon", "")) }
    var apogeeFt by remember { mutableStateOf(pref("apogeeFt", "10000")) }
    var drogueRate by remember { mutableStateOf(pref("drogueRate", "60")) }
    var mainRate by remember { mutableStateOf(pref("mainRate", "18")) }
    var mainDeploy by remember { mutableStateOf(pref("mainDeploy", "700")) }
    var maxSteering by remember { mutableStateOf(pref("maxSteering", "25")) }
    var tapModeLaunch by remember { mutableStateOf(true) }
    var didAutoSeed by remember { mutableStateOf(false) }

    var result by remember { mutableStateOf<FlightStabilizationResult?>(null) }
    var computing by remember { mutableStateOf(false) }
    var errorMessage by remember { mutableStateOf<String?>(null) }
    val scope = rememberCoroutineScope()

    fun persist() {
        prefs.edit()
            .putString("launchLat", launchLat).putString("launchLon", launchLon)
            .putString("landingLat", landingLat).putString("landingLon", landingLon)
            .putString("apogeeFt", apogeeFt)
            .putString("drogueRate", drogueRate).putString("mainRate", mainRate)
            .putString("mainDeploy", mainDeploy).putString("maxSteering", maxSteering)
            .apply()
    }

    // Seed the apogee and descent fields from the rocket once (iOS
    // seedFromRocket); the write-back guard below swallows the echo.
    val store = container.profileStore
    fun targetRocket(): com.tinkerbug.tinkerrocket.session.Rocket? =
        rocketId?.let(store::rocket) ?: store.activeRocket
    LaunchedEffect(Unit) {
        targetRocket()?.let { r ->
            apogeeFt = fmtD(r.apogeeAglFt)
            drogueRate = fmtD(r.drogueRateFps)
            mainRate = fmtD(r.mainRateFps)
            mainDeploy = fmtD(r.mainDeployAltAglFt)
        }
    }

    // #191: valid apogee and descent-field edits flow back into the rocket.
    fun writeBack(value: String, get: (Double) -> Boolean, set: (Double) -> Unit) {
        val v = value.toDoubleOrNull() ?: return
        if (v <= 0) return
        if (get(v)) return // same-value guard
        set(v)
    }
    fun updateRocket(mutate: (com.tinkerbug.tinkerrocket.session.Rocket) -> com.tinkerbug.tinkerrocket.session.Rocket) {
        targetRocket()?.let { r ->
            container.fleetScope.launch { store.updateRocket(r.id, mutate) }
        }
    }
    LaunchedEffect(apogeeFt) {
        writeBack(apogeeFt, { targetRocket()?.apogeeAglFt == it }) { v ->
            updateRocket { it.copy(apogeeAglFt = v) }
        }
    }
    LaunchedEffect(drogueRate) {
        writeBack(drogueRate, { targetRocket()?.drogueRateFps == it }) { v ->
            updateRocket { it.copy(drogueRateFps = v) }
        }
    }
    LaunchedEffect(mainRate) {
        writeBack(mainRate, { targetRocket()?.mainRateFps == it }) { v ->
            updateRocket { it.copy(mainRateFps = v) }
        }
    }
    LaunchedEffect(mainDeploy) {
        writeBack(mainDeploy, { targetRocket()?.mainDeployAltAglFt == it }) { v ->
            updateRocket { it.copy(mainDeployAltAglFt = v) }
        }
    }

    // First GPS fix seeds blank points — never clobbers typed/restored values.
    LaunchedEffect(phoneFix) {
        val f = phoneFix ?: return@LaunchedEffect
        if (didAutoSeed) return@LaunchedEffect
        didAutoSeed = true
        if (launchLat.isBlank()) { launchLat = fmtCoord(f.lat); launchLon = fmtCoord(f.lon) }
        if (landingLat.isBlank()) { landingLat = fmtCoord(f.lat); landingLon = fmtCoord(f.lon) }
        persist()
    }

    // ── Map ──────────────────────────────────────────────────────────────
    var mapRef by remember { mutableStateOf<MapLibreMap?>(null) }
    // #1615: MapLibre's setup runs in the view's own remember (see MapScreen).
    val mapView = remember {
        org.maplibre.android.MapLibre.getInstance(context)
        org.maplibre.android.MapLibre.setConnected(true)
        MapView(context).apply {
            onCreate(null)
            getMapAsync { map ->
                val lat = launchLat.toDoubleOrNull()
                val lon = launchLon.toDoubleOrNull()
                if (lat != null && lon != null) {
                    map.moveCamera(CameraUpdateFactory.newLatLngZoom(LatLng(lat, lon), 12.0))
                }
                mapRef = map
            }
        }
    }
    DisposableEffect(Unit) {
        mapView.onStart(); mapView.onResume()
        onDispose { mapView.onPause(); mapView.onStop(); mapView.onDestroy() }
    }

    fun refreshOverlays() {
        val style = mapRef?.style ?: return
        fun pt(latS: String, lonS: String): Point? {
            val la = latS.toDoubleOrNull() ?: return null
            val lo = lonS.toDoubleOrNull() ?: return null
            return Point.fromLngLat(lo, la)
        }
        pt(launchLat, launchLon)?.let {
            style.getSourceAs<GeoJsonSource>(DC_LAUNCH_SRC)?.setGeoJson(Feature.fromGeometry(it))
        }
        pt(landingLat, landingLon)?.let {
            style.getSourceAs<GeoJsonSource>(DC_LANDING_SRC)?.setGeoJson(Feature.fromGeometry(it))
        }
        val r = result
        if (r != null) {
            style.getSourceAs<GeoJsonSource>(DC_FLIGHT_STABILIZATION_SRC)?.setGeoJson(
                Feature.fromGeometry(Point.fromLngLat(r.flightStabilizationLon, r.flightStabilizationLat)),
            )
            style.getSourceAs<GeoJsonSource>(DC_TRACK_SRC)?.setGeoJson(
                Feature.fromGeometry(
                    LineString.fromLngLats(r.descentTrack.map { Point.fromLngLat(it.lon, it.lat) }),
                ),
            )
            pt(launchLat, launchLon)?.let { l ->
                style.getSourceAs<GeoJsonSource>(DC_BOOST_SRC)?.setGeoJson(
                    Feature.fromGeometry(
                        LineString.fromLngLats(
                            listOf(l, Point.fromLngLat(r.flightStabilizationLon, r.flightStabilizationLat)),
                        ),
                    ),
                )
            }
        }
    }

    // Style install: keyed on `tr` so a light/dark flip repaints the overlay
    // tokens.  Without it the layers keep the theme they were installed with.
    // It has no layer menu: the one picked elsewhere if it is a USGS one.
    val layer = rememberMapLayer(
        container, launchLat.toDoubleOrNull()?.let { la -> launchLon.toDoubleOrNull()?.let { la to it } },
    )
    val source = layer.basemap(googleAvailable = false).tileSource ?: TileSource.USGS_IMAGERY_TOPO
    LaunchedEffect(mapRef, tr, source) {
        val map = mapRef ?: return@LaunchedEffect
        map.setStyle(
            Style.Builder().fromJson(
                driftCastStyleJson(container, source),
            ),
        ) { style ->
            installDriftCastLayers(style, tr)
            refreshOverlays()
        }
    }

    // Tap-to-place, registered once per map.  Deliberately NOT keyed on `tr`:
    // MapLibre cannot unregister a click listener, so a theme flip would stack
    // a second one and every tap would fire twice.
    LaunchedEffect(mapRef) {
        val map = mapRef ?: return@LaunchedEffect
        map.addOnMapClickListener { latLng ->
            if (tapModeLaunch) {
                launchLat = fmtCoord(latLng.latitude)
                launchLon = fmtCoord(latLng.longitude)
            } else {
                landingLat = fmtCoord(latLng.latitude)
                landingLon = fmtCoord(latLng.longitude)
            }
            persist()
            refreshOverlays()
            true
        }
    }
    LaunchedEffect(mapRef, result, launchLat, landingLat, launchLon, landingLon) {
        refreshOverlays()
    }

    // Whether the cast flies two rates: the rocket's Drogue switch, and with
    // no rocket (the fields stand alone) always.  A rocket with no drogue
    // shows one rate, and its two hidden fields hold nothing back.
    val castHasDrogue = targetRocket()?.hasDrogue ?: true
    // The pyro channel that has the say about its main deploy height.
    val castMain = targetRocket()?.let { store.settingsOf(it.id) }?.pyroMain
    val inputsValid = listOf(launchLat, launchLon, landingLat, landingLon)
        .all { it.toDoubleOrNull() != null } &&
        (listOf(apogeeFt, mainRate, maxSteering) + if (castHasDrogue) listOf(drogueRate, mainDeploy) else emptyList())
            .all { (it.toDoubleOrNull() ?: 0.0) > 0 }

    // ── UI ───────────────────────────────────────────────────────────────
    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 8.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Reverse Drift Cast", style = MaterialTheme.typography.titleMedium)
            TextButton(onClick = {
                phoneFix?.let { f ->
                    if (tapModeLaunch) {
                        launchLat = fmtCoord(f.lat); launchLon = fmtCoord(f.lon)
                    } else {
                        landingLat = fmtCoord(f.lat); landingLon = fmtCoord(f.lon)
                    }
                    persist()
                }
            }) { Text("Use GPS") }
        }

        Row(
            Modifier.fillMaxWidth().padding(horizontal = 16.dp),
            horizontalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            SegChip("Set Launch", tapModeLaunch) { tapModeLaunch = true }
            SegChip("Set Landing", !tapModeLaunch) { tapModeLaunch = false }
        }

        Box(Modifier.fillMaxWidth().height(300.dp).padding(top = 6.dp)) {
            AndroidView(factory = { mapView }, modifier = Modifier.fillMaxSize())
            // #1092 item 3: iOS DriftCastView.swift:742 carries the same pill.
            // Top-end, not bottom-end: this map box is a fixed 300 dp, and in
            // landscape its bottom edge lands at the screen edge, where a
            // bottom-anchored pill is clipped (seen on the Pixel 8). The top
            // corner is always on screen and nothing else occupies it here.
            OfflinePill(Modifier.align(Alignment.TopEnd).padding(8.dp))
        }

        Column(Modifier.fillMaxWidth().padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                DcField("Launch lat", launchLat, Modifier.weight(1f)) { launchLat = it; persist() }
                DcField("Launch lon", launchLon, Modifier.weight(1f)) { launchLon = it; persist() }
            }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                DcField("Landing lat", landingLat, Modifier.weight(1f)) { landingLat = it; persist() }
                DcField("Landing lon", landingLon, Modifier.weight(1f)) { landingLon = it; persist() }
            }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                DcField("Apogee ft", apogeeFt, Modifier.weight(1f)) { apogeeFt = it; persist() }
                DcField("Max steer °", maxSteering, Modifier.weight(1f)) { maxSteering = it; persist() }
            }
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                if (castHasDrogue) {
                    DcField("Drogue ft/s", drogueRate, Modifier.weight(1f)) { drogueRate = it; persist() }
                    DcField("Main ft/s", mainRate, Modifier.weight(1f)) { mainRate = it; persist() }
                    if (castMain == null) DcField("Main alt ft", mainDeploy, Modifier.weight(1f)) { mainDeploy = it; persist() }
                } else {
                    DcField("Descent ft/s", mainRate, Modifier.weight(1f)) { mainRate = it; persist() }
                }
            }
            if (castHasDrogue) castMain?.let { PyroMainRow(it) }

            if (computing) {
                Row(
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    CircularProgressIndicator(Modifier.height(22.dp))
                    Text("Fetching winds + casting…")
                }
            } else {
                Button(
                    enabled = inputsValid,
                    onClick = {
                        computing = true
                        errorMessage = null
                        scope.launch {
                            val outcome = withContext(Dispatchers.IO) {
                                when (
                                    val w = container.windForecasts.winds(
                                        landingLat.toDouble(), landingLon.toDouble(),
                                        System.currentTimeMillis(),
                                    )
                                ) {
                                    is WindFetchResult.Failed -> w.message
                                    is WindFetchResult.Fetched -> computeFlightStabilizationPoint(
                                        launchLat = launchLat.toDouble(),
                                        launchLon = launchLon.toDouble(),
                                        landingLat = landingLat.toDouble(),
                                        landingLon = landingLon.toDouble(),
                                        apogeeAglFt = apogeeFt.toDouble(),
                                        // No drogue: the one rate above the main
                                        // deploy altitude too, which splits nothing.
                                        drogueRateFps = (if (castHasDrogue) drogueRate else mainRate).toDouble(),
                                        mainRateFps = mainRate.toDouble(),
                                        mainDeployAglFt = if (castHasDrogue && castMain == null) {
                                            mainDeploy.toDouble()
                                        } else {
                                            targetRocket()?.mainDeployAltAglFt ?: 700.0
                                        },
                                        windProfile = w.profile,
                                        maxSteeringDeg = maxSteering.toDouble(),
                                    )
                                }
                            }
                            computing = false
                            when (outcome) {
                                is FlightStabilizationResult -> result = outcome
                                is String -> errorMessage = outcome
                            }
                        }
                    },
                    modifier = Modifier.fillMaxWidth(),
                ) { Text("Calculate flight stabilization point") }
            }
            errorMessage?.let {
                Text(it, color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall)
            }

            result?.let { r ->
                Card {
                    Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                        Text(
                            if (r.feasible) "FEASIBLE" else "NOT FEASIBLE",
                            style = MaterialTheme.typography.titleMedium,
                            color = if (r.feasible) tr.statusOk else tr.statusBad,
                        )
                        r.infeasibleReason?.let {
                            Text(it, style = MaterialTheme.typography.bodySmall, color = tr.statusBad)
                        }
                        MetricRow("Steering", rootFmt("%.1f° @ %.0f°", r.steeringAngleDeg, r.steeringBearingDeg))
                        MetricRow("Flight stabilization point", rootFmt("%.6f, %.6f", r.flightStabilizationLat, r.flightStabilizationLon))
                        MetricRow("Verification error", rootFmt("%.0f m", r.landingErrorM))
                        MetricRow("Total drift", rootFmt("%.0f m", r.totalDriftM))
                        MetricRow("Descent time", rootFmt("%.0f s", r.totalDescentTimeS))
                        MetricRow("Wind layers", "${r.windProfile.layers.size}")
                    }
                }
                // DriftCast 3D (Phase 9): the planned cast as an orbitable
                // scene — pad, boost line, flight stabilization point, wind-driven
                // descent, verified landing.  Bounded height inside the
                // scrolling column; drags on the canvas orbit instead of
                // scrolling, which is the point of the view.
                Card {
                    Box(Modifier.fillMaxWidth().height(380.dp)) {
                        DriftCast3DCanvas(r)
                    }
                }
            }
        }
    }
}

// ── Pieces ──────────────────────────────────────────────────────────────

@Composable
private fun SegChip(label: String, selected: Boolean, onClick: () -> Unit) {
    if (selected) {
        Button(onClick = onClick) { Text(label) }
    } else {
        OutlinedButton(onClick = onClick) { Text(label) }
    }
}

@Composable
private fun DcField(label: String, value: String, modifier: Modifier = Modifier, onChange: (String) -> Unit) {
    OutlinedTextField(
        value = value,
        onValueChange = onChange,
        label = { Text(label) },
        singleLine = true,
        modifier = modifier,
    )
}

@Composable
private fun MetricRow(label: String, value: String) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(value, fontFamily = FontFamily.Monospace)
    }
}

private fun fmtD(d: Double): String =
    if (d == d.toLong().toDouble()) d.toLong().toString() else d.toString()

/**
 * #1055: a coordinate the screen can read back on EVERY phone. The Kotlin
 * `"%.5f".format(x)` extension formats in the JVM default locale, so on a
 * decimal-comma locale (da, de, fr, es, most of Europe and South America) it
 * wrote "55,67890" and `toDoubleOrNull()` returned null — Drift Cast was
 * unusable there. iOS uses `String(format: "%.6f")`, which is
 * locale-independent; match its width too (%.5f was ~a metre coarser).
 */
private fun fmtCoord(d: Double): String = String.format(Locale.ROOT, "%.6f", d)

/** Display-only numbers rendered locale-independently (the Metric rows). */
private fun rootFmt(fmt: String, vararg args: Any?): String = String.format(Locale.ROOT, fmt, *args)

private const val DC_LAUNCH_SRC = "dc-launch-src"
private const val DC_LANDING_SRC = "dc-landing-src"
private const val DC_FLIGHT_STABILIZATION_SRC = "dc-flight-stabilization-src"
private const val DC_TRACK_SRC = "dc-track-src"
private const val DC_BOOST_SRC = "dc-boost-src"

/**
 * Launch red · landing green · flight stabilization blue · boost dashed blue · descent
 * solid purple — matching iOS (DriftCastView.swift:147/150/153 for the pins,
 * :169-174 for the lines).
 *
 * Every element was rotated before 2026-08-12: launch drew blue, landing drew
 * RED (iOS's launch-pad colour), flight stabilization purple, and the two lines had each
 * other's dash pattern.  With two phones out at a launch that is a recovery
 * hazard, not a style nit — the same one FlightTrajectoryScreen records fixing.
 */
private fun installDriftCastLayers(style: Style, c: TrColors) {
    listOf(DC_BOOST_SRC, DC_TRACK_SRC, DC_LAUNCH_SRC, DC_LANDING_SRC, DC_FLIGHT_STABILIZATION_SRC)
        .forEach { style.addSource(GeoJsonSource(it)) }
    style.addLayer(
        LineLayer("dc-boost", DC_BOOST_SRC)
            .withProperties(
                lineColor(c.driftCastBoost.toArgb()), lineWidth(2f),
                lineOpacity(0.5f), lineDasharray(arrayOf(8f, 6f)),
            ),
    )
    style.addLayer(
        LineLayer("dc-track", DC_TRACK_SRC)
            .withProperties(lineColor(c.driftCastDescent.toArgb()), lineWidth(3f)),
    )
    fun pin(id: String, src: String, color: Int) = style.addLayer(
        CircleLayer(id, src).withProperties(
            circleRadius(8f), circleColor(color),
            circleStrokeWidth(2.5f), circleStrokeColor("#FFFFFF"),
        ),
    )
    pin("dc-launch", DC_LAUNCH_SRC, c.launchSite.toArgb())
    pin("dc-landing", DC_LANDING_SRC, c.landingSite.toArgb())
    pin("dc-flight-stabilization", DC_FLIGHT_STABILIZATION_SRC, c.flightStabilizationPoint.toArgb())
}

private fun driftCastStyleJson(container: AppContainer, source: TileSource): String = """
{
  "version": 8,
  "sources": {
    "usgs": {
      "type": "raster",
      "tiles": ["${container.tileProxy.templateFor(source)}"],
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

/**
 * The dashboard's Settings tab: [settings] gets the callback its Flight stabilization
 * row uses to open the Reverse Drift Cast, which then takes the tab's place
 * until its back (docs/plans/rockets-and-devices.md, "Drift Prediction").
 */
@Composable
internal fun DashboardSettingsTab(
    container: AppContainer,
    settings: @Composable (openReverseDriftCast: (java.util.UUID) -> Unit) -> Unit,
) {
    var reverseCastFor by remember { mutableStateOf<java.util.UUID?>(null) }
    val id = reverseCastFor
    if (id != null) {
        DriftCastScreen(container = container, onBack = { reverseCastFor = null }, rocketId = id)
    } else {
        settings { reverseCastFor = it }
    }
}
