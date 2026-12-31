package com.tinkerbug.tinkerrocket.app

import android.text.format.DateUtils
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableDoubleStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.toArgb
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import com.tinkerbug.tinkerrocket.maps.ESTIMATED_TILE_BYTES
import com.tinkerbug.tinkerrocket.maps.OfflineRegion
import com.tinkerbug.tinkerrocket.maps.RegionSpec
import com.tinkerbug.tinkerrocket.maps.TileDownloader
import com.tinkerbug.tinkerrocket.maps.TileMath
import com.tinkerbug.tinkerrocket.app.theme.TrMapPlate
import com.tinkerbug.tinkerrocket.app.theme.TrSpacing
import com.tinkerbug.tinkerrocket.maps.OfflineAreaText
import com.tinkerbug.tinkerrocket.maps.TileSource
import com.tinkerbug.tinkerrocket.session.DeviceSession
import kotlinx.coroutines.launch
import org.maplibre.android.camera.CameraUpdateFactory
import org.maplibre.android.geometry.LatLng
import org.maplibre.android.maps.MapLibreMap
import org.maplibre.android.maps.MapView
import org.maplibre.android.maps.Style
import org.maplibre.android.style.layers.FillLayer
import org.maplibre.android.style.layers.LineLayer
import org.maplibre.android.style.layers.PropertyFactory.fillColor
import org.maplibre.android.style.layers.PropertyFactory.fillOpacity
import org.maplibre.android.style.layers.PropertyFactory.lineColor
import org.maplibre.android.style.layers.PropertyFactory.lineWidth
import org.maplibre.android.style.sources.GeoJsonSource
import org.maplibre.geojson.Feature
import org.maplibre.geojson.Point
import org.maplibre.geojson.Polygon
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import java.util.Locale
import androidx.compose.material3.Surface
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import kotlinx.coroutines.flow.MutableStateFlow

/**
 * Map tab router: rocket map → Offline Maps manager → Save Area sheet
 * (iOS: OfflineMapsView + SaveAreaView, shared entry from the Rocket Map).
 */
@Composable
fun MapTab(
    container: AppContainer,
    session: DeviceSession?,
    /** #1676: the fleet on screen (the demo's, in demo mode), for a pin per rocket. */
    fleet: com.tinkerbug.tinkerrocket.session.FleetManager<DeviceSession>? = null,
) {
    var route by remember { mutableStateOf("map") }

    // #1939: the landing predictor is the container's and runs for the whole
    // connected session (AppContainer.routeDeviceBindings); this tab only
    // reads it. It used to attach here and detach on dispose, so with another
    // tab showing it fetched no pad winds and made no predictions.
    val predictor = container.landingPredictor

    // Saved landings: the switch and rows under the map (iOS MapView's panel).
    val landings by container.landingLog.landings.collectAsState()
    val phone by container.phoneLocation.location.collectAsState()
    val system by container.units.system.collectAsState()
    var showSaved by rememberShowSavedLandings()
    var center by remember { mutableStateOf<MapCenterRequest?>(null) }
    var nonce by remember { mutableStateOf(0) }
    val fix by remember(session) { session?.lastValidRocketFix ?: MutableStateFlow(null) }.collectAsState()
    val layer = rememberMapLayer(
        container, fix?.let { it.latitude to it.longitude } ?: phone?.let { it.lat to it.lon },
    )

    when (route) {
        "map" -> MapAndPanel(
            Modifier.fillMaxSize(),
            map = {
                MapScreen(
                    proxy = container.tileProxy,
                    session = session,
                    layer = layer,
                    units = system,
                    predictor = predictor,
                    phoneLocation = container.phoneLocation,
                    googleAvailable = container.googleMapsAvailable,
                    onManageOffline = { route = "offline" },
                    savedLandings = if (showSaved) landings else emptyList(),
                    centerRequest = center,
                    rocketPins = fleet?.let { rememberRocketMapPins(it, session) },
                )
            },
            panel = {
                SavedLandingsPanel(
                    landings = landings,
                    shown = showSaved,
                    onShownChange = { showSaved = it },
                    phone = phone,
                    system = system,
                    onSelect = { l -> centerOn(l, ++nonce)?.let { center = it } },
                )
            },
        )
        "offline" -> OfflineMapsScreen(
            container = container,
            onBack = { route = "map" },
            onAdd = { route = "save" },
        )
        else -> SaveAreaScreen(
            container = container,
            // Rocket, else the PHONE, else the continental-US centroid.
            // Without the phone step this opened in Kansas whenever the
            // rocket had no fix — which is every time you save an area
            // before flying, i.e. always. You save imagery for where you
            // are, and the phone knows where that is.
            initialCenter = session?.lastValidRocketFix?.value
                ?.let { LatLng(it.latitude, it.longitude) }
                ?: container.phoneLocation.location.value
                    ?.let { LatLng(it.lat, it.lon) }
                ?: LatLng(39.8283, -98.5795),
            onDone = { route = "offline" },
        )
    }
}

/**
 * The same two pages over a screen that must keep what was typed into it, as
 * the iOS sheet does.
 */
@Composable
internal fun OfflineMapsDialog(container: AppContainer, around: Pair<Double, Double>?, onClose: () -> Unit) {
    var adding by remember { mutableStateOf(false) }
    Dialog(
        onDismissRequest = { if (adding) adding = false else onClose() },
        properties = DialogProperties(usePlatformDefaultWidth = false),
    ) {
        Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
            if (adding) {
                SaveAreaScreen(
                    container,
                    initialCenter = around?.let { LatLng(it.first, it.second) } ?: LatLng(39.8283, -98.5795),
                    onDone = { adding = false },
                )
            } else {
                OfflineMapsScreen(container, onBack = onClose, onAdd = { adding = true }, back = "Done")
            }
        }
    }
}

// ── Offline Maps manager ────────────────────────────────────────────────

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun OfflineMapsScreen(container: AppContainer, onBack: () -> Unit, onAdd: () -> Unit, back: String = "← Map") {
    // To the map it was opened from: from the Rocket Map the bar's Back went
    // past it to the dashboard, and from Saved Landings the app was left
    // (#2157 GAP-E6).
    BackHandler(onBack = onBack)
    val regions by container.regionStore.regions.collectAsState()
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    // Gets the missing tiles of one area at a time.
    val downloader = remember { TileDownloader(container.tileCache) }
    var completing by remember { mutableStateOf<java.util.UUID?>(null) }
    val phase by downloader.phase.collectAsState()
    val done by downloader.done.collectAsState()
    val total by downloader.total.collectAsState()

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        // Two rows where large text leaves no room for the button.
        FlowRow(
            Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            itemVerticalAlignment = Alignment.CenterVertically,
        ) {
            Row(verticalAlignment = Alignment.CenterVertically) {
                TextButton(onClick = onBack) { Text(back) }
                Text("Offline Maps", style = MaterialTheme.typography.titleLarge)
            }
            OutlinedButton(onClick = onAdd) { Text("＋ Save area") }
        }

        if (regions.isEmpty()) {
            Text(
                "No offline areas yet. Save a launch site's map while you have signal.",
                style = MaterialTheme.typography.bodyMedium,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
        regions.forEach { r ->
            Card {
                Row(
                    Modifier.fillMaxWidth().padding(12.dp),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Column(Modifier.weight(1f)) {
                        Text(r.name, style = MaterialTheme.typography.bodyLarge)
                        Text(
                            "${String.format(Locale.ROOT, "%.1f", r.radiusMeters / 1000)} km · z${r.minZoom}–${r.maxZoom} · " +
                                "${formatMb(r.bytes)} · ${r.tileSource?.displayName ?: r.source}",
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                        Text(
                            "Saved ${DateUtils.getRelativeTimeSpanString(r.savedAtMs)}",
                            style = MaterialTheme.typography.labelSmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                        OfflineAreaText.missing(r.failed, r.tileCount)?.let { missing ->
                            Text(missing, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
                            if (completing == r.id && phase == TileDownloader.Phase.DOWNLOADING) {
                                LinearProgressIndicator(
                                    progress = { if (total > 0) done.toFloat() / total else 0f },
                                    modifier = Modifier.fillMaxWidth(),
                                )
                            } else {
                                if (completing == r.id && phase == TileDownloader.Phase.FAILED) {
                                    Text(
                                        OfflineAreaText.FAILED,
                                        style = MaterialTheme.typography.bodySmall,
                                        color = MaterialTheme.colorScheme.error,
                                    )
                                }
                                // The same area again: tiles that are there are not fetched twice.
                                TextButton(
                                    enabled = phase != TileDownloader.Phase.DOWNLOADING,
                                    onClick = {
                                        completing = r.id
                                        downloader.start(r.spec, r.source, completing = true) { tiles, bytes, failed ->
                                            container.regionStore.completed(r, tiles, bytes, failed)
                                        }
                                    },
                                ) { Text(OfflineAreaText.GET_MISSING) }
                            }
                        }
                    }
                    TextButton(onClick = {
                        container.fleetScope.launch { container.regionStore.delete(r) }
                    }) { Text("Delete", color = MaterialTheme.colorScheme.error) }
                }
            }
        }
        if (regions.isNotEmpty()) {
            Text(
                "Total offline storage · ${formatMb(container.regionStore.totalBytes)} " +
                    "across ${regions.size} region${if (regions.size == 1) "" else "s"}",
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

private fun formatMb(bytes: Long): String {
    val mb = bytes / 1_048_576.0
    return if (mb < 0.1) "0 MB" else String.format(Locale.ROOT, "%.0f MB", mb)
}

// ── Save Area ───────────────────────────────────────────────────────────

@Composable
fun SaveAreaScreen(container: AppContainer, initialCenter: LatLng, onDone: () -> Unit) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val context = androidx.compose.ui.platform.LocalContext.current

    var source by remember { mutableStateOf(TileSource.USGS_IMAGERY_TOPO) }
    var radiusKm by remember { mutableDoubleStateOf(5.0) }
    var maxZoom by remember { mutableDoubleStateOf(16.0) }
    var name by remember { mutableStateOf("") }
    var centerLat by remember { mutableDoubleStateOf(initialCenter.latitude) }
    var centerLon by remember { mutableDoubleStateOf(initialCenter.longitude) }

    val downloader = remember { TileDownloader(container.tileCache) }
    val phase by downloader.phase.collectAsState()
    val done by downloader.done.collectAsState()
    val total by downloader.total.collectAsState()
    val bytes by downloader.bytes.collectAsState()
    val failed by downloader.failed.collectAsState()

    // Never ask deeper than the source actually serves.  The USGS basemaps
    // stop at 16; a request for 17/18 404s every tile in the band, and the
    // downloader counts a 404 as done with 0 bytes — so the deeper levels
    // padded the estimate with tiles that could never arrive and downloaded
    // nothing.  Also re-clamps a value left over from a deeper source.
    val effectiveMaxZoom = minOf(maxZoom.toInt(), source.maxZoom)

    val spec = RegionSpec(
        centerLat = centerLat, centerLon = centerLon,
        radiusMeters = radiusKm * 1000, minZoom = 10, maxZoom = effectiveMaxZoom,
    )
    val tileCount = TileMath.tileCount(spec)
    val estMb = tileCount * ESTIMATED_TILE_BYTES / 1_048_576.0
    val tooBig = estMb > 200
    val defaultName = String.format(Locale.ROOT, "Area %.3f, %.3f", centerLat, centerLon)   // #1055

    // Recording the region belongs to the downloader (it hands us the
    // totals when it succeeds), because it outlives this screen — backing
    // out mid-download used to let the run finish with nobody left to write
    // the manifest, stranding the whole region's tiles on disk.  All that is
    // left here is leaving the screen.
    LaunchedEffect(phase) {
        if (phase == TileDownloader.Phase.FINISHED) onDone()
    }
    // As Cancel, which a download holds too.
    BackHandler { if (phase != TileDownloader.Phase.DOWNLOADING) onDone() }

    var mapRef by remember { mutableStateOf<MapLibreMap?>(null) }
    // #1615: MapLibre's setup runs in the view's own remember (see MapScreen).
    val mapView = remember {
        org.maplibre.android.MapLibre.getInstance(context)
        org.maplibre.android.MapLibre.setConnected(true)
        MapView(context).apply {
            onCreate(null)
            getMapAsync { map ->
                map.moveCamera(CameraUpdateFactory.newLatLngZoom(initialCenter, 12.0))
                map.addOnCameraIdleListener {
                    // #1045: the centre is part of what is being downloaded.
                    // Letting the map keep writing it mid-run made the saved
                    // manifest describe an area the tiles are not for.
                    if (downloader.phase.value != TileDownloader.Phase.DOWNLOADING) {
                        centerLat = map.cameraPosition.target?.latitude ?: centerLat
                        centerLon = map.cameraPosition.target?.longitude ?: centerLon
                    }
                }
                mapRef = map
            }
        }
    }
    DisposableEffect(Unit) {
        mapView.onStart(); mapView.onResume()
        onDispose { mapView.onPause(); mapView.onStop(); mapView.onDestroy() }
    }

    // Style (re)install on source change — circle layers re-added each time.
    LaunchedEffect(mapRef, source, tr) {
        val map = mapRef ?: return@LaunchedEffect
        map.setStyle(Style.Builder().fromJson(saveAreaStyleJson(container, source))) { style ->
            val src = GeoJsonSource(CIRCLE_SOURCE)
            src.setGeoJson(circleFeature(centerLat, centerLon, radiusKm * 1000))
            style.addSource(src)
            style.addLayer(
                FillLayer(CIRCLE_FILL, CIRCLE_SOURCE)
                    .withProperties(fillColor(tr.mapControl.toArgb()), fillOpacity(0.15f)),
            )
            style.addLayer(
                LineLayer(CIRCLE_LINE, CIRCLE_SOURCE)
                    .withProperties(lineColor(tr.mapControl.toArgb()), lineWidth(2f)),
            )
        }
    }
    // Circle tracks center/radius (diff-based source update, no reload).
    LaunchedEffect(mapRef, centerLat, centerLon, radiusKm) {
        mapRef?.style?.getSourceAs<GeoJsonSource>(CIRCLE_SOURCE)
            ?.setGeoJson(circleFeature(centerLat, centerLon, radiusKm * 1000))
    }

    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 8.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            TextButton(onClick = onDone, enabled = phase != TileDownloader.Phase.DOWNLOADING) {
                Text("Cancel")
            }
            Text("Save area offline", style = MaterialTheme.typography.titleMedium)
            // Same picker rows as the map's basemap menu.  The list is the
            // cacheable sources only — an online-only source can't be saved
            // for offline use by its provider's terms, so it is never an
            // option here rather than a cycle step that silently skips.
            TileSourcePickerButton(
                selected = source,
                options = DOWNLOADABLE_SOURCES,
                onSelect = { source = it },
                // #1045: frozen for the run, as on iOS — the source is part of
                // what is being fetched, not a live preference.
                enabled = phase != TileDownloader.Phase.DOWNLOADING,
            )
        }

        Box(Modifier.fillMaxWidth().height(280.dp)) {
            AndroidView(factory = { mapView }, modifier = Modifier.fillMaxSize())
            // Center crosshair = the region center used for the download.
            Text(
                "⌖",
                style = MaterialTheme.typography.headlineLarge,
                color = tr.mapControl,
                modifier = Modifier.align(Alignment.Center),
            )
        }

        Column(Modifier.fillMaxWidth().padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            val inputsEnabled = phase != TileDownloader.Phase.DOWNLOADING   // #1045
            SliderRow(
                "Radius", String.format(Locale.ROOT, "%.1f km", radiusKm), radiusKm, 1.0..20.0,
                enabled = inputsEnabled,
            ) { radiusKm = (it * 2).toInt() / 2.0 }
            SliderRow(
                "Detail (max zoom)", "z$effectiveMaxZoom", maxZoom,
                13.0..source.maxZoom.toDouble().coerceAtLeast(13.0),
                enabled = inputsEnabled,
            ) { maxZoom = it.toInt().toDouble() }

            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                Text("Estimate", color = MaterialTheme.colorScheme.onSurfaceVariant)
                Text(
                    String.format(Locale.ROOT, "~$tileCount tiles · ~%.0f MB", estMb),
                    fontFamily = FontFamily.Monospace,
                    color = if (tooBig) tr.statusWarn else MaterialTheme.colorScheme.onSurface,
                )
            }
            if (tooBig) {
                Text(
                    "Large download. Try a smaller radius or lower max zoom.",
                    style = MaterialTheme.typography.bodySmall,
                    color = tr.statusWarn,
                )
            }

            OutlinedTextField(
                value = name,
                onValueChange = { name = it },
                label = { Text(defaultName) },
                singleLine = true,
                modifier = Modifier.fillMaxWidth(),
            )

            // A run that reached nothing used to end silently on a saved
            // 0 MB area — the failure only showed up at the field.
            if (phase == TileDownloader.Phase.FAILED) {
                Text(
                    OfflineAreaText.FAILED,
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.error,
                )
            }

            if (phase == TileDownloader.Phase.DOWNLOADING) {
                LinearProgressIndicator(
                    progress = { if (total > 0) done.toFloat() / total else 0f },
                    modifier = Modifier.fillMaxWidth(),
                )
                Text(
                    String.format(Locale.ROOT, "$done / $total tiles · %.0f MB", bytes / 1_048_576.0) +
                        // Visible AS IT HAPPENS; afterwards the saved area
                        // says it in the list.
                        if (failed > 0) " · $failed failed" else "",
                    style = MaterialTheme.typography.bodySmall,
                    fontFamily = FontFamily.Monospace,
                    color = if (failed > 0) tr.statusWarn
                    else MaterialTheme.colorScheme.onSurfaceVariant,
                )
                OutlinedButton(
                    onClick = { downloader.cancel() },
                    modifier = Modifier.fillMaxWidth(),
                ) { Text("Cancel download") }
            } else {
                Button(
                    onClick = {
                        // #1045: snapshot EVERYTHING the manifest row will
                        // record, beside the name that already was. The
                        // completion callback runs minutes later and used to
                        // read the live Compose state, so a slider or source
                        // moved during the run was written into a row
                        // describing tiles that were never fetched — an
                        // offline area the map then renders as blank where the
                        // manifest says it is covered. iOS hoisted the same
                        // values in dc1bc29; the Android half was never done.
                        val regionName = name.ifBlank { defaultName }
                        val downloadedSpec = spec
                        val downloadedSource = source.key
                        val downloadedLat = centerLat
                        val downloadedLon = centerLon
                        val downloadedRadiusM = radiusKm * 1000
                        val downloadedMaxZoom = effectiveMaxZoom
                        downloader.start(downloadedSpec, downloadedSource) { tileCount, byteCount, failedCount ->
                            container.regionStore.add(
                                OfflineRegion(
                                    name = regionName,
                                    lat = downloadedLat, lon = downloadedLon,
                                    radiusMeters = downloadedRadiusM,
                                    minZoom = 10, maxZoom = downloadedMaxZoom,
                                    source = downloadedSource,
                                    tileCount = tileCount, bytes = byteCount,
                                    savedAtMs = System.currentTimeMillis(),
                                    failed = failedCount,
                                ),
                            )
                        }
                    },
                    modifier = Modifier.fillMaxWidth(),
                ) { Text("Download $tileCount tiles") }
            }
        }
    }
}

@Composable
private fun SliderRow(
    title: String,
    valueLabel: String,
    value: Double,
    range: ClosedFloatingPointRange<Double>,
    /** #1045: frozen while a download is running — it defines what is being fetched. */
    enabled: Boolean = true,
    onChange: (Double) -> Unit,
) {
    Column {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(title, color = MaterialTheme.colorScheme.onSurfaceVariant)
            Text(valueLabel, fontFamily = FontFamily.Monospace)
        }
        Slider(
            value = value.toFloat(),
            onValueChange = { onChange(it.toDouble()) },
            valueRange = range.start.toFloat()..range.endInclusive.toFloat(),
            enabled = enabled,
        )
    }
}

private const val CIRCLE_SOURCE = "region-circle-src"
private const val CIRCLE_FILL = "region-circle-fill"
private const val CIRCLE_LINE = "region-circle-line"

private fun saveAreaStyleJson(container: AppContainer, source: TileSource): String = """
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

/** Geodesic-enough circle for km radii (same small-angle math as RegionSpec). */
private fun circleFeature(lat: Double, lon: Double, radiusM: Double, points: Int = 64): Feature {
    val dLat = radiusM / 111_320.0
    val dLon = radiusM / (111_320.0 * max(0.01, cos(Math.toRadians(lat))))
    val ring = (0..points).map { i ->
        val a = 2.0 * Math.PI * i / points
        Point.fromLngLat(lon + dLon * sin(a), lat + dLat * cos(a))
    }
    return Feature.fromGeometry(Polygon.fromLngLats(listOf(ring)))
}
