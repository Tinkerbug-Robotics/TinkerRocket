package com.tinkerbug.tinkerrocket.app

import android.content.Context
import android.content.Intent
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Path
import androidx.activity.compose.BackHandler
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
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.DatePicker
import androidx.compose.material3.DatePickerDialog
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.TimePicker
import androidx.compose.material3.rememberDatePickerState
import androidx.compose.material3.rememberTimePickerState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import com.tinkerbug.tinkerrocket.app.theme.TrColors
import com.tinkerbug.tinkerrocket.app.theme.TrMapPlate
import com.tinkerbug.tinkerrocket.app.theme.TrSpacing
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.DriftCast
import com.tinkerbug.tinkerrocket.session.DriftPrediction
import com.tinkerbug.tinkerrocket.session.DriftPredictionText
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.LandingForecast
import com.tinkerbug.tinkerrocket.session.Rocket
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import com.tinkerbug.tinkerrocket.session.UnitSystem
import com.tinkerbug.tinkerrocket.session.WindFetchResult
import com.tinkerbug.tinkerrocket.session.WindForecasts
import com.tinkerbug.tinkerrocket.session.predictLanding
import com.tinkerbug.tinkerrocket.session.rocketNamed
import com.tinkerbug.tinkerrocket.session.pyroMain
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.maplibre.android.camera.CameraUpdateFactory
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.geometry.LatLngBounds
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.layers.CircleLayer
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.Property
import org.maplibre.android.style.layers.PropertyFactory.circleColor
import org.maplibre.android.style.layers.PropertyFactory.circleRadius
import org.maplibre.android.style.layers.PropertyFactory.circleStrokeColor
import org.maplibre.android.style.layers.PropertyFactory.circleStrokeWidth
import org.maplibre.android.style.layers.PropertyFactory.iconAllowOverlap
import org.maplibre.android.style.layers.PropertyFactory.iconAnchor
import org.maplibre.android.style.layers.PropertyFactory.iconIgnorePlacement
import org.maplibre.android.style.layers.PropertyFactory.iconImage
import org.maplibre.android.style.layers.PropertyFactory.lineColor
import org.maplibre.android.style.layers.PropertyFactory.lineWidth
import org.maplibre.android.style.layers.SymbolLayer
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.geojson.Feature
import org.maplibre.geojson.LineString
import org.maplibre.geojson.Point
import java.time.Instant
import java.time.LocalDate
import java.time.LocalTime
import java.time.ZoneId
import java.time.ZoneOffset
import java.time.ZonedDateTime
import java.time.format.DateTimeFormatter
import java.time.temporal.ChronoUnit
import java.util.Locale
import java.util.UUID

/**
 * Drift Prediction (docs/plans/rockets-and-devices.md, "Drift Prediction"):
 * where a rocket lands if it flies at a given day and time, from the
 * forecast winds at the pad.  The front page's tool, and the connected bar's
 * wind icon, which opens it on the rocket that page is about ([openOn],
 * [driftPredictionRocket]); the Reverse Drift Cast (where to aim for a target)
 * lives in a rocket's Flight stabilization settings.
 *
 * Map: the pad (red; a tap moves it), the predicted landing (green flag) and
 * the descent track.  Rocket: a picker and the rocket's descent figures,
 * which save to the rocket (with no rockets they stand alone, unsaved).
 * Launch: the pad and the launch time, which stay as they were left.  Predict
 * fetches the Open-Meteo forecast for that hour and casts the descent from an
 * apogee straight over the pad, the drogue open from apogee down to the main.
 * The winds of the launch day stay on the phone ([WindForecasts]), so it
 * predicts with no signal too, and opens on the prediction made before.
 */
internal const val DRIFT_PREDICTION_TITLE: String = "Drift Prediction"

/**
 * The rocket Drift Prediction opens on from a connected page (user,
 * 2026-12-27, "the rocket that is active"): the one the board on [session]
 * flies in, for a base station the board it follows ([rocketNamed]).  Where
 * the app cannot name that rocket (the board is in none, or a base station
 * hears a board My Devices does not have), the active rocket.  Null with
 * neither: the screen then picks as it does from the front page.
 * iOS `BLEFleet.driftPredictionRocket`.
 */
internal fun driftPredictionRocket(
    session: DeviceSession,
    profiles: RocketProfileStore,
    knownDevices: KnownDeviceStore?,
    isVirtual: Boolean,
): UUID? {
    val followed = session.focusRocketId.value.takeIf { session.isBaseStation }
    val named = rocketNamed(
        session.identity.value, followed, session.remoteRockets.value, profiles, knownDevices,
        shared = followed != null && session.isDuplicateIdSuspected(followed),
        isVirtual = isVirtual,
    )
    return named?.rocketId ?: profiles.activeRocket?.id
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun DriftPredictionScreen(container: AppContainer, onBack: () -> Unit, openOn: UUID? = null) {
    BackHandler(onBack = onBack)
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val context = LocalContext.current
    val prefs = remember { context.getSharedPreferences("driftprediction", Context.MODE_PRIVATE) }
    val store = container.profileStore
    val rockets by store.rockets.collectAsState()
    val units by container.units.system.collectAsState()
    val scope = rememberCoroutineScope()

    AskForLocation(container.phoneLocation)
    DisposableEffect(Unit) {
        container.phoneLocation.start()
        onDispose { container.phoneLocation.stop() }
    }
    val phoneFix by container.phoneLocation.location.collectAsState()

    // ── Rocket: the one it was opened on, else the last one used here, else
    //    the active one, else the first ──
    var chosenId by remember {
        // The rocket it was opened on is the one used here from now on.
        val opened = openOn?.takeIf { id -> store.rockets.value.any { it.id == id } }
        if (opened != null) prefs.edit().putString("rocketId", opened.toString()).apply()
        mutableStateOf(
            opened
                ?: prefs.getString("rocketId", null)?.let { runCatching { UUID.fromString(it) }.getOrNull() },
        )
    }
    val savedRocket: Rocket? = rockets.firstOrNull { it.id == chosenId }
        ?: store.activeRocket?.let { a -> rockets.firstOrNull { it.id == a.id } }
        ?: rockets.firstOrNull()
    // With no rockets the fields stand alone, unsaved.
    var standalone by remember { mutableStateOf(Rocket.makeDefault("", System.currentTimeMillis())) }
    val rocket = savedRocket ?: standalone
    val editRocket: ((Rocket) -> Rocket) -> Unit = { mutate ->
        val r = savedRocket
        if (r != null) {
            container.fleetScope.launch { store.updateRocket(r.id, mutate) }
        } else {
            standalone = mutate(standalone)
        }
    }

    // ── Launch: the pad and the time, as they were left. The first pad is
    //    where the phone is, and a time that has passed is the next whole hour ──
    fun pref(key: String) = (prefs.getString(key, "") ?: "").replace(',', '.')
    var padLat by remember { mutableStateOf(pref("padLat")) }
    var padLon by remember { mutableStateOf(pref("padLon")) }
    fun pad(): Pair<Double, Double>? = padLat.toDoubleOrNull()?.let { la -> padLon.toDoubleOrNull()?.let { la to it } }
    var needsPad by remember { mutableStateOf(pad() == null) }
    val keptLaunchMs = remember { keptLaunchMs(prefs.getLong("launchAtMs", 0), System.currentTimeMillis()) }
    var launchAtMs by remember { mutableLongStateOf(keptLaunchMs ?: nextWholeHourMs(System.currentTimeMillis())) }
    fun setPad(lat: Double, lon: Double) {
        padLat = fmtCoord(lat)
        padLon = fmtCoord(lon)
        needsPad = false
        prefs.edit().putString("padLat", padLat).putString("padLon", padLon).apply()
    }
    LaunchedEffect(phoneFix) {
        val f = phoneFix ?: return@LaunchedEffect
        if (needsPad) setPad(f.lat, f.lon)
    }

    fun predict(r: Rocket, lat: Double, lon: Double, at: Long, winds: (Double, Double, Long) -> WindFetchResult) =
        predictLanding(
            launchLat = lat, launchLon = lon,
            apogeeAglFt = r.apogeeAglFt,
            drogueRateFps = r.rateAboveMainFps,
            mainRateFps = r.mainRateFps,
            mainDeployAglFt = r.mainDeployAltAglFt,
            launchTimeUtcMs = at,
            fetchWinds = winds,
        )

    // The prediction made before, again from the winds that were saved then.
    var forecast by remember {
        mutableStateOf(
            keptLaunchMs?.let { at ->
                val (lat, lon) = pad() ?: return@let null
                container.windForecasts.saved(lat, lon, at)?.let { winds ->
                    (predict(rocket, lat, lon, at) { _, _, _ -> WindFetchResult.Fetched(winds) }
                        as? LandingForecast.Predicted)?.prediction
                }
            },
        )
    }
    var computing by remember { mutableStateOf(false) }
    var errorMessage by remember { mutableStateOf<String?>(null) }

    // ── Map ──────────────────────────────────────────────────────────────
    val layer = rememberMapLayer(container, pad())
    val basemap = layer.basemap(container.googleMapsAvailable)
    var offlineMaps by remember { mutableStateOf(false) }
    var googleAttribution by remember { mutableStateOf<String?>(null) }
    var mapRef by remember { mutableStateOf<MapLibreMap?>(null) }
    // #1615: MapLibre's setup runs in the view's own remember (see MapScreen).
    val mapView = remember {
        org.maplibre.android.MapLibre.getInstance(context)
        org.maplibre.android.MapLibre.setConnected(true)
        MapView(context).apply {
            onCreate(null)
            getMapAsync { map -> mapRef = map }
        }
    }
    DisposableEffect(Unit) {
        mapView.onStart(); mapView.onResume()
        onDispose { mapView.onPause(); mapView.onStop(); mapView.onDestroy() }
    }

    fun refreshOverlays() {
        val style = mapRef?.style ?: return
        val la = padLat.toDoubleOrNull()
        val lo = padLon.toDoubleOrNull()
        if (la != null && lo != null) {
            style.getSourceAs<GeoJsonSource>(DP_PAD_SRC)
                ?.setGeoJson(Feature.fromGeometry(Point.fromLngLat(lo, la)))
        }
        val f = forecast
        if (f != null) {
            style.getSourceAs<GeoJsonSource>(DP_LANDING_SRC)
                ?.setGeoJson(Feature.fromGeometry(Point.fromLngLat(f.landingLon, f.landingLat)))
            if (f.track.size >= 2) {
                style.getSourceAs<GeoJsonSource>(DP_TRACK_SRC)?.setGeoJson(
                    Feature.fromGeometry(LineString.fromLngLats(f.track.map { Point.fromLngLat(it.lon, it.lat) })),
                )
            }
        } else {
            style.getSourceAs<GeoJsonSource>(DP_LANDING_SRC)?.setGeoJson(EMPTY_FEATURES)
            style.getSourceAs<GeoJsonSource>(DP_TRACK_SRC)?.setGeoJson(EMPTY_FEATURES)
        }
    }

    // Style install/swap (a swap reloads everything, so the overlays are
    // re-added each time).  Keyed on `tr` so a light/dark flip repaints them.
    LaunchedEffect(mapRef, basemap, tr) {
        val map = mapRef ?: return@LaunchedEffect
        val raster = basemap.tileSource
        val builder = if (raster == null) {
            Style.Builder().fromUri(OPENFREEMAP_STYLE_URI)
        } else {
            Style.Builder().fromJson(rasterStyleJson(container.tileProxy, raster))
        }
        map.setStyle(builder) { style ->
            if (raster != null && !raster.cacheable) style.getSource("usgs")?.isVolatile = true
            installDriftPredictionLayers(style, tr, context.resources.displayMetrics.density)
            refreshOverlays()
        }
    }
    // A tap moves the pad.  Registered once per map: MapLibre cannot
    // unregister a click listener, so keying this on anything else stacks them.
    LaunchedEffect(mapRef) {
        val map = mapRef ?: return@LaunchedEffect
        map.addOnMapClickListener { latLng ->
            setPad(latLng.latitude, latLng.longitude)
            forecast = null
            true
        }
    }
    LaunchedEffect(mapRef, padLat, padLon, forecast) { refreshOverlays() }
    // Centre on the pad when it first appears; frame pad + landing after a prediction.
    var centred by remember { mutableStateOf(false) }
    LaunchedEffect(mapRef, padLat, padLon) {
        val map = mapRef ?: return@LaunchedEffect
        if (centred) return@LaunchedEffect
        val la = padLat.toDoubleOrNull() ?: return@LaunchedEffect
        val lo = padLon.toDoubleOrNull() ?: return@LaunchedEffect
        map.moveCamera(CameraUpdateFactory.newLatLngZoom(LatLng(la, lo), 13.0))
        centred = true
    }
    // Offline with no pad yet: the saved area.
    val savedArea by layer.area.collectAsState()
    LaunchedEffect(mapRef, savedArea) {
        val area = savedArea ?: return@LaunchedEffect
        if (!centred) mapRef?.moveCamera(area.camera())
    }
    LaunchedEffect(mapRef, forecast) {
        val map = mapRef ?: return@LaunchedEffect
        val f = forecast ?: return@LaunchedEffect
        runCatching {
            if (f.distanceM < 50.0) {
                map.animateCamera(CameraUpdateFactory.newLatLngZoom(LatLng(f.launchLat, f.launchLon), 14.0))
            } else {
                val bounds = LatLngBounds.Builder()
                    .include(LatLng(f.launchLat, f.launchLon))
                    .include(LatLng(f.landingLat, f.landingLon))
                    .build()
                map.animateCamera(CameraUpdateFactory.newLatLngBounds(bounds, 80))
            }
        }
    }
    // Map Tiles display policy: the live Google copyright beside the name.
    LaunchedEffect(basemap) {
        while (basemap == Basemap.GOOGLE_SATELLITE && googleAttribution == null) {
            googleAttribution = fetchGoogleAttribution(container.tileProxy)
            if (googleAttribution == null) kotlinx.coroutines.delay(10_000)
        }
    }

    // With no drogue only the one rate counts: the hidden fields can't hold
    // the button back.
    val inputsValid = padLat.toDoubleOrNull() != null && padLon.toDoubleOrNull() != null &&
        rocket.apogeeAglFt > 0 && rocket.rateAboveMainFps > 0 && rocket.mainRateFps > 0 &&
        (!rocket.hasDrogue || rocket.mainDeployAltAglFt > 0)

    if (offlineMaps) {
        OfflineMapsDialog(container, around = pad() ?: phoneFix?.let { it.lat to it.lon }) { offlineMaps = false }
    }

    // ── UI ───────────────────────────────────────────────────────────────
    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 8.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            TextButton(onClick = {
                phoneFix?.let { f -> setPad(f.lat, f.lon); forecast = null }
            }, enabled = phoneFix != null) { Text("Use GPS") }
            Text(DRIFT_PREDICTION_TITLE, style = MaterialTheme.typography.titleMedium)
            TextButton(onClick = onBack) { Text("Done") }
        }

        Box(Modifier.fillMaxWidth().height(300.dp)) {
            AndroidView(factory = { mapView }, modifier = Modifier.fillMaxSize())
            BasemapMenuButton(
                selected = basemap,
                options = Basemap.options(container.googleMapsAvailable),
                onSelect = { layer.pick(it.key) },
                onManageOffline = { offlineMaps = true },
                modifier = Modifier.align(Alignment.TopEnd).padding(TrSpacing.rowSpacing),
            )
            OfflinePill(Modifier.align(Alignment.BottomEnd).padding(8.dp))
            TrMapPlate(Modifier.align(Alignment.BottomStart).padding(TrSpacing.rowSpacing)) {
                Column(Modifier.padding(horizontal = 8.dp, vertical = 5.dp)) {
                    Text(basemap.label, style = MaterialTheme.typography.labelMedium, fontWeight = FontWeight.Bold)
                    Text(
                        basemap.attribution(googleAttribution),
                        fontSize = 9.sp, lineHeight = 12.sp,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }

        Column(Modifier.fillMaxWidth().padding(16.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            // ── Rocket ───────────────────────────────────────────────────
            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text("Rocket", style = MaterialTheme.typography.titleMedium)
                    if (savedRocket != null) {
                        RocketPicker(savedRocket, rockets) { id ->
                            chosenId = id
                            prefs.edit().putString("rocketId", id.toString()).apply()
                            forecast = null
                        }
                    } else {
                        PlainCaption("Add a rocket to save these.")
                    }
                    // Keyed on the rocket so its fields re-seed on a switch.
                    androidx.compose.runtime.key(savedRocket?.id) {
                        RocketRecoveryFields(rocket, savedRocket?.let { store.settingsOf(it.id) }?.pyroMain, editRocket)
                    }
                }
            }

            // ── Launch ───────────────────────────────────────────────────
            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text("Launch", style = MaterialTheme.typography.titleMedium)
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        CoordField("Latitude", padLat, Modifier.weight(1f)) {
                            padLat = it; needsPad = false; forecast = null
                            prefs.edit().putString("padLat", it).apply()
                        }
                        CoordField("Longitude", padLon, Modifier.weight(1f)) {
                            padLon = it; needsPad = false; forecast = null
                            prefs.edit().putString("padLon", it).apply()
                        }
                    }
                    val far = phoneFix?.let { f ->
                        pad()?.let { (la, lo) ->
                            DriftPredictionText.padFar(DriftCast.haversineM(f.lat, f.lon, la, lo), units)
                        }
                    }
                    far?.let { PlainCaption(it) }
                    LaunchTimeRow(launchAtMs) { launchAtMs = it; forecast = null }
                    PlainCaption("Forecast winds, up to 16 days ahead.")
                }
            }

            // ── Predict ──────────────────────────────────────────────────
            if (computing) {
                Row(horizontalArrangement = Arrangement.spacedBy(10.dp), verticalAlignment = Alignment.CenterVertically) {
                    CircularProgressIndicator(Modifier.height(22.dp))
                    Text("Fetching the forecast…")
                }
            } else {
                Button(
                    enabled = inputsValid,
                    modifier = Modifier.fillMaxWidth(),
                    onClick = {
                        computing = true
                        errorMessage = null
                        val r = rocket
                        val lat = padLat.toDouble()
                        val lon = padLon.toDouble()
                        val at = launchAtMs
                        scope.launch {
                            val outcome = withContext(Dispatchers.IO) {
                                predict(r, lat, lon, at, container.windForecasts::winds)
                            }
                            computing = false
                            when (outcome) {
                                is LandingForecast.Predicted -> {
                                    forecast = outcome.prediction
                                    prefs.edit().putLong("launchAtMs", at).apply()
                                }
                                is LandingForecast.Failed -> { forecast = null; errorMessage = outcome.message }
                            }
                        }
                    },
                ) { Text("Predict") }
            }
            errorMessage?.let {
                Text(it, color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall)
            }

            // ── Landing ──────────────────────────────────────────────────
            forecast?.let { f -> LandingCard(f, savedRocket?.name.orEmpty(), launchAtMs, units) }
        }
    }
}

// ── Pieces ──────────────────────────────────────────────────────────────

@Composable
private fun RocketPicker(selected: Rocket, rockets: List<Rocket>, onSelect: (UUID) -> Unit) {
    var open by remember { mutableStateOf(false) }
    Box {
        OutlinedButton(onClick = { open = true }) { Text(selected.name.ifEmpty { "Rocket" } + "  ▾") }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            rockets.forEach { r ->
                DropdownMenuItem(
                    text = { Text(r.name.ifEmpty { "Rocket" }) },
                    onClick = { open = false; onSelect(r.id) },
                )
            }
        }
    }
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
private fun LaunchTimeRow(launchAtMs: Long, onChange: (Long) -> Unit) {
    val context = LocalContext.current
    val zone = ZoneId.systemDefault()
    val local = Instant.ofEpochMilli(launchAtMs).atZone(zone)
    var pickDate by remember { mutableStateOf(false) }
    var pickTime by remember { mutableStateOf(false) }
    Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
        OutlinedButton(onClick = { pickDate = true }) {
            Text(local.format(DateTimeFormatter.ofPattern("EEE d MMM yyyy", Locale.getDefault())))
        }
        OutlinedButton(onClick = { pickTime = true }) {
            Text(clockLabel(context, launchAtMs))
        }
    }
    if (pickDate) {
        // The date picker speaks UTC midnights.
        val state = rememberDatePickerState(
            initialSelectedDateMillis = local.toLocalDate().atStartOfDay(ZoneOffset.UTC).toInstant().toEpochMilli(),
        )
        DatePickerDialog(
            onDismissRequest = { pickDate = false },
            confirmButton = {
                TextButton(onClick = {
                    pickDate = false
                    state.selectedDateMillis?.let { ms ->
                        val day = Instant.ofEpochMilli(ms).atZone(ZoneOffset.UTC).toLocalDate()
                        onChange(ZonedDateTime.of(day, local.toLocalTime(), zone).toInstant().toEpochMilli())
                    }
                }) { Text("OK") }
            },
            dismissButton = { TextButton(onClick = { pickDate = false }) { Text("Cancel") } },
        ) { DatePicker(state = state) }
    }
    if (pickTime) {
        val state = rememberTimePickerState(
            initialHour = local.hour,
            initialMinute = local.minute,
            is24Hour = android.text.format.DateFormat.is24HourFormat(context),
        )
        AlertDialog(
            onDismissRequest = { pickTime = false },
            title = { Text("Launch time") },
            text = { TimePicker(state = state) },
            confirmButton = {
                TextButton(onClick = {
                    pickTime = false
                    val day: LocalDate = local.toLocalDate()
                    onChange(
                        ZonedDateTime.of(day, LocalTime.of(state.hour, state.minute), zone).toInstant().toEpochMilli(),
                    )
                }) { Text("OK") }
            },
            dismissButton = { TextButton(onClick = { pickTime = false }) { Text("Cancel") } },
        )
    }
}

@Composable
private fun LandingCard(f: DriftPrediction, rocket: String, launchAtMs: Long, units: UnitSystem) {
    val context = LocalContext.current
    val fetched = f.windProfile.fetchedAtMs?.let { whenLabel(context, it) }
    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("Landing", style = MaterialTheme.typography.titleMedium)
            Metric("Position", rootFmt("%.6f, %.6f", f.landingLat, f.landingLon))
            Metric("Distance from pad", UnitFormatter.distance(f.distanceM, units))
            Metric("Bearing", DriftCast.bearingLabel(f.bearingDeg))
            Metric("Descent time", descentTimeLabel(f.descentTimeS))
            f.windProfile.hourMs?.let { Metric("Winds for", whenLabel(context, it)) }
            fetched?.let { Metric("Forecast from", it) }
            Metric(
                "Ground elevation",
                UnitFormatter.altitude(DriftCast.ftToM(f.windProfile.groundElevFt), units),
            )
            TextButton(onClick = {
                val text = DriftPredictionText.share(f, rocket, whenLabel(context, launchAtMs), fetched, units)
                val send = Intent(Intent.ACTION_SEND).setType("text/plain").putExtra(Intent.EXTRA_TEXT, text)
                context.startActivity(Intent.createChooser(send, null))
            }) { Text("Share") }

            HorizontalDivider(Modifier.padding(vertical = 6.dp))
            Text("Winds", style = MaterialTheme.typography.titleSmall)
            Row(Modifier.fillMaxWidth()) {
                TableCell("Altitude AGL", Modifier.weight(1f), header = true)
                TableCell("Speed", Modifier.weight(1f), header = true)
                TableCell("From", Modifier.weight(1f), header = true)
            }
            f.windProfile.layers.forEach { l ->
                Row(Modifier.fillMaxWidth()) {
                    TableCell(UnitFormatter.altitude(DriftCast.ftToM(l.altFt), units), Modifier.weight(1f))
                    TableCell(DriftPredictionText.wind(l.speedKts, units), Modifier.weight(1f))
                    TableCell(
                        rootFmt("%.0f° ", l.directionDeg) + DriftCast.compassLabel(l.directionDeg),
                        Modifier.weight(1f),
                    )
                }
            }
        }
    }
}

@Composable
private fun Metric(label: String, value: String) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(value, fontFamily = FontFamily.Monospace)
    }
}

@Composable
private fun TableCell(text: String, modifier: Modifier, header: Boolean = false) {
    Text(
        text,
        modifier = modifier,
        style = if (header) MaterialTheme.typography.labelMedium else MaterialTheme.typography.bodySmall,
        color = if (header) MaterialTheme.colorScheme.onSurfaceVariant else MaterialTheme.colorScheme.onSurface,
        fontFamily = if (header) null else FontFamily.Monospace,
    )
}

@Composable
private fun PlainCaption(text: String) {
    Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
}

@Composable
private fun CoordField(label: String, value: String, modifier: Modifier, onChange: (String) -> Unit) {
    OutlinedTextField(
        value = value,
        onValueChange = { onChange(it.replace(',', '.')) },
        label = { Text(label) },
        singleLine = true,
        modifier = modifier,
    )
}

/** The next whole hour after [nowMs], in the phone's time zone. */
internal fun nextWholeHourMs(nowMs: Long, zone: ZoneId = ZoneId.systemDefault()): Long =
    Instant.ofEpochMilli(nowMs).atZone(zone).truncatedTo(ChronoUnit.HOURS).plusHours(1)
        .toInstant().toEpochMilli()

/** The launch time used last, until an hour after it: then it says nothing about the next flight. */
internal fun keptLaunchMs(savedMs: Long, nowMs: Long): Long? = savedMs.takeIf { it + 3_600_000 > nowMs }

/** "1:00 PM" or "13:00", as the phone's clock is set. */
private fun clockLabel(context: Context, ms: Long): String =
    android.text.format.DateFormat.getTimeFormat(context).format(java.util.Date(ms))

/** "Tue, Dec 29, 1:00 PM", in the phone's time zone and language. */
internal fun whenLabel(context: Context, ms: Long): String {
    val locale = Locale.getDefault()
    val day = java.text.SimpleDateFormat(android.text.format.DateFormat.getBestDateTimePattern(locale, "EEEMMMd"), locale)
    return "${day.format(java.util.Date(ms))}, ${clockLabel(context, ms)}"
}

/** Seconds as "m:ss" (and the seconds), e.g. 155 → "2:35 (155 s)". */
internal fun descentTimeLabel(seconds: Double): String {
    val s = Math.round(seconds).coerceAtLeast(0)
    return String.format(Locale.ROOT, "%d:%02d (%d s)", s / 60, s % 60, s)
}

/** #1055: coordinates written so every locale can read them back. */
private fun fmtCoord(d: Double): String = String.format(Locale.ROOT, "%.6f", d)

private fun rootFmt(fmt: String, vararg args: Any?): String = String.format(Locale.ROOT, fmt, *args)

private const val DP_PAD_SRC = "dp-pad-src"
private const val DP_LANDING_SRC = "dp-landing-src"
private const val DP_TRACK_SRC = "dp-track-src"
private const val DP_FLAG_IMAGE = "dp-flag"
private val EMPTY_FEATURES = org.maplibre.geojson.FeatureCollection.fromFeatures(emptyList())

/**
 * Pad red, descent track purple, predicted landing a green flag labelled
 * "Predicted Landing" (the label is drawn into the flag's bitmap: a raster
 * style has no font stack for a text layer).
 */
private fun installDriftPredictionLayers(style: Style, c: TrColors, density: Float) {
    listOf(DP_TRACK_SRC, DP_PAD_SRC, DP_LANDING_SRC).forEach { style.addSource(GeoJsonSource(it)) }
    style.addImage(DP_FLAG_IMAGE, flagBitmap(density, c.landingSite.toArgb(), "Predicted Landing"))
    style.addLayer(
        LineLayer("dp-track", DP_TRACK_SRC)
            .withProperties(lineColor(c.driftCastDescent.toArgb()), lineWidth(3f)),
    )
    style.addLayer(
        CircleLayer("dp-pad", DP_PAD_SRC).withProperties(
            circleRadius(8f), circleColor(c.launchSite.toArgb()),
            // White ring: chrome for contrast over imagery (see MapScreen).
            circleStrokeWidth(2.5f), circleStrokeColor("#FFFFFF"),
        ),
    )
    style.addLayer(
        SymbolLayer("dp-landing", DP_LANDING_SRC).withProperties(
            iconImage(DP_FLAG_IMAGE),
            iconAnchor(Property.ICON_ANCHOR_BOTTOM_LEFT),
            iconAllowOverlap(true),
            iconIgnorePlacement(true),
        ),
    )
}

/** A flag on a pole, its foot at the bitmap's bottom-left corner, with [label] beside it. */
private fun flagBitmap(density: Float, color: Int, label: String): Bitmap {
    val d = density
    val poleH = 30 * d
    val flagW = 16 * d
    val flagH = 11 * d
    val text = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textSize = 12 * d
        isFakeBoldText = true
        this.color = android.graphics.Color.WHITE
    }
    val halo = Paint(text).apply {
        style = Paint.Style.STROKE
        strokeWidth = 3 * d
        this.color = android.graphics.Color.BLACK
    }
    val textX = 3 * d + flagW + 4 * d
    val w = (textX + text.measureText(label) + 4 * d).toInt()
    val h = (poleH + 2 * d).toInt()
    val bmp = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
    val canvas = Canvas(bmp)
    val pole = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        this.color = android.graphics.Color.WHITE
        strokeWidth = 2.5f * d
    }
    val poleX = 2 * d
    canvas.drawLine(poleX, h.toFloat(), poleX, h - poleH, pole)
    val fill = Paint(Paint.ANTI_ALIAS_FLAG).apply { this.color = color }
    val outline = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        this.color = android.graphics.Color.WHITE
        style = Paint.Style.STROKE
        strokeWidth = 1.5f * d
    }
    val top = h - poleH
    val flag = Path().apply {
        moveTo(poleX, top)
        lineTo(poleX + flagW, top + flagH / 2)
        lineTo(poleX, top + flagH)
        close()
    }
    canvas.drawPath(flag, fill)
    canvas.drawPath(flag, outline)
    val baseline = top + flagH - 1 * d
    canvas.drawText(label, textX, baseline, halo)
    canvas.drawText(label, textX, baseline, text)
    return bmp
}
