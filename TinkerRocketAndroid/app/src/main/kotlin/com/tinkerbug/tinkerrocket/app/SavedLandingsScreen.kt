package com.tinkerbug.tinkerrocket.app

import android.content.Context
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.Flag
import androidx.compose.material.icons.filled.MoreVert
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.MutableState
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.key
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.layout.Layout
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.Constraints
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.session.SavedLanding
import com.tinkerbug.tinkerrocket.session.SavedLandingText
import com.tinkerbug.tinkerrocket.session.UnitSystem
import kotlinx.coroutines.delay
import org.maplibre.android.geometry.LatLng

/**
 * A one-shot "move the map here" from outside the map (a Saved Landings row).
 * [nonce] makes a second tap on the same row move it again.
 */
data class MapCenterRequest(val lat: Double, val lon: Double, val nonce: Int)

/** Where to walk for [l], as a center request ([SavedLanding.walkTarget]). */
internal fun centerOn(l: SavedLanding, nonce: Int): MapCenterRequest? =
    l.walkTarget()?.let { MapCenterRequest(it.first, it.second, nonce) }

/**
 * The Rocket Map's "Saved Landings" switch, kept across launches (iOS
 * `@AppStorage("showSavedLandings")`).
 */
@Composable
fun rememberShowSavedLandings(): MutableState<Boolean> {
    val prefs = LocalContext.current.getSharedPreferences("map_prefs", Context.MODE_PRIVATE)
    val state = remember { mutableStateOf(prefs.getBoolean("showSavedLandings", false)) }
    LaunchedEffect(state.value) { prefs.edit().putBoolean("showSavedLandings", state.value).apply() }
    return state
}

/**
 * A map with its Saved Landings: under it, and beside it on a low screen, a
 * turned phone.  Under the map the list left the map no height there (#2157
 * GAP-E4).  Both in one layout, so that a turn moves the map and does not make
 * a new one; the list scrolls where it is taller than its place.
 *
 * The map is drawn for the screen it was made on, as MapLibre reads how dense
 * that is once: on another one (a folded phone's other screen) it is made anew.
 */
@Composable
internal fun MapAndPanel(modifier: Modifier, map: @Composable () -> Unit, panel: @Composable () -> Unit) {
    Layout(
        content = {
            Box { key(LocalDensity.current.density) { map() } }
            Box(Modifier.verticalScroll(rememberScrollState())) { panel() }
        },
        modifier = modifier,
    ) { (mapPart, panelPart), constraints ->
        val width = constraints.maxWidth
        val height = constraints.maxHeight
        if (height < LOW_MAP.roundToPx() && width > height) {
            val panelWidth = minOf(PANEL_BESIDE.roundToPx(), width / 2)
            val list = panelPart.measure(Constraints(minWidth = panelWidth, maxWidth = panelWidth, maxHeight = height))
            val shown = mapPart.measure(Constraints.fixed(width - panelWidth, height))
            layout(width, height) {
                shown.place(0, 0)
                list.place(width - panelWidth, 0)
            }
        } else {
            // Half the height at most, with the largest text too: the map keeps the rest.
            val list = panelPart.measure(Constraints(minWidth = width, maxWidth = width, maxHeight = height / 2))
            val shown = mapPart.measure(Constraints.fixed(width, height - list.height))
            layout(width, height) {
                shown.place(0, 0)
                list.place(0, height - list.height)
            }
        }
    }
}

/** Under this height the list stands beside the map. */
private val LOW_MAP = 400.dp
private val PANEL_BESIDE = 300.dp

/**
 * "Saved Landings" under a map (iOS `SavedLandingsPanel`): a switch that shows
 * the last three saved landings on the map, and one row per landing that
 * centers the map on where to walk.
 */
@Composable
fun SavedLandingsPanel(
    landings: List<SavedLanding>,
    shown: Boolean,
    onShownChange: (Boolean) -> Unit,
    phone: PhoneLocationManager.PhoneFix?,
    system: UnitSystem,
    onSelect: (SavedLanding) -> Unit,
) {
    val tr = TrTheme.colors
    // The ages tick; ten seconds is plenty for "12 min ago".
    var nowMs by remember { mutableLongStateOf(System.currentTimeMillis()) }
    LaunchedEffect(shown) {
        while (shown) {
            nowMs = System.currentTimeMillis()
            delay(10_000)
        }
    }
    Surface(tonalElevation = 2.dp) {
        Column(Modifier.fillMaxWidth()) {
            Row(
                Modifier.fillMaxWidth().padding(horizontal = 16.dp, vertical = 4.dp),
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.SpaceBetween,
            ) {
                Text(
                    "Saved Landings",
                    style = MaterialTheme.typography.titleSmall,
                    fontWeight = FontWeight.SemiBold,
                )
                Switch(
                    checked = shown,
                    onCheckedChange = onShownChange,
                    colors = SwitchDefaults.colors(checkedTrackColor = tr.savedLanding),
                )
            }
            if (!shown) return@Column
            if (landings.isEmpty()) {
                HorizontalDivider()
                Text(
                    "No saved landings yet. The app saves each flight's last position and " +
                        "landing prediction while it flies.",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                    modifier = Modifier.padding(horizontal = 16.dp, vertical = 10.dp),
                )
                return@Column
            }
            landings.forEach { l ->
                HorizontalDivider()
                Row(
                    Modifier
                        .fillMaxWidth()
                        .clickable { onSelect(l) }
                        .padding(start = 16.dp, end = 4.dp).padding(vertical = 8.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(12.dp),
                ) {
                    Icon(
                        if (l.landed) Icons.Filled.CheckCircle else Icons.Filled.Flag,
                        contentDescription = if (l.landed) "Landed" else "Link lost in the air",
                        tint = tr.savedLanding,
                    )
                    Column(Modifier.weight(1f)) {
                        Text(l.rocketName, style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.SemiBold)
                        Text(
                            SavedLandingText.launchLine(l),
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                        Text(
                            SavedLandingText.heardLine(l, nowMs, phone?.lat, phone?.lon, system),
                            style = MaterialTheme.typography.bodySmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                        SavedLandingText.peakLine(l, system)?.let {
                            Text(
                                it,
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                        l.prediction?.let {
                            Text(
                                SavedLandingText.predictionLine(it, system),
                                style = MaterialTheme.typography.bodySmall,
                                color = MaterialTheme.colorScheme.onSurfaceVariant,
                            )
                        }
                        SavedLandingText.places(l).firstOrNull()?.let {
                            Text(
                                it.position,
                                style = MaterialTheme.typography.bodySmall.copy(fontFamily = FontFamily.Monospace),
                            )
                        }
                    }
                    LandingPlacesMenu(l)
                }
            }
        }
    }
}

/**
 * What can be done with a saved landing's coordinates.  Copy is first: with no
 * signal another map app may open on a blank map.
 */
@Composable
private fun LandingPlacesMenu(landing: SavedLanding) {
    val places = SavedLandingText.places(landing)
    if (places.isEmpty()) return
    val actions = positionActions()
    var open by remember { mutableStateOf(false) }
    var noMapApp by remember { mutableStateOf(false) }

    @Composable
    fun item(text: String, onClick: () -> Unit) =
        DropdownMenuItem({ Text(text) }, onClick = { open = false; onClick() })

    Box {
        IconButton({ open = true }) {
            Icon(Icons.Filled.MoreVert, contentDescription = "Position of ${landing.rocketName}")
        }
        DropdownMenu(open, onDismissRequest = { open = false }) {
            places.forEachIndexed { n, place ->
                if (n > 0) HorizontalDivider()
                Text(
                    place.title, Modifier.padding(horizontal = 12.dp, vertical = 6.dp),
                    style = MaterialTheme.typography.labelMedium, color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                item("Copy Position") { actions.copy(place.position) }
                item("Share Position") { actions.share(place.shared) }
                item("Open in Maps") {
                    noMapApp = !actions.openInMaps(
                        place.latitude, place.longitude, "${landing.rocketName}, ${place.title}",
                    )
                }
            }
        }
    }
    if (noMapApp) {
        AlertDialog(
            onDismissRequest = { noMapApp = false },
            confirmButton = { TextButton({ noMapApp = false }) { Text("OK") } },
            title = { Text("No Map App") },
            text = { Text("This phone has no app that opens a position. Copy it instead.") },
        )
    }
}

/**
 * Saved Landings from the home screen: the last three flights' landings on a
 * map, with no board connected and no signal needed (the pins are on the
 * phone; a saved USGS area gives the imagery).  Same map and offline-area
 * routes as the Map tab.
 */
@Composable
fun SavedLandingsScreen(container: AppContainer, onBack: () -> Unit) {
    var route by remember { mutableStateOf("map") }
    val landings by container.landingLog.landings.collectAsState()
    val phone by container.phoneLocation.location.collectAsState()
    val system by container.units.system.collectAsState()
    var shown by remember { mutableStateOf(true) }
    var nonce by remember { mutableStateOf(0) }
    var center by remember { mutableStateOf(landings.firstOrNull()?.let { centerOn(it, 0) }) }
    val layer = rememberMapLayer(container, center?.let { it.lat to it.lon } ?: phone?.let { it.lat to it.lon })

    when (route) {
        "map" -> Column(Modifier.fillMaxSize()) {
            // To the front page: the app was left (#2157 GAP-E6).
            BackHandler(onBack = onBack)
            Row(Modifier.fillMaxWidth().padding(horizontal = 4.dp), verticalAlignment = Alignment.CenterVertically) {
                TextButton(onClick = onBack) { Text("← Back") }
                Text("Saved Landings", style = MaterialTheme.typography.titleMedium)
            }
            MapAndPanel(
                Modifier.weight(1f),
                map = {
                    MapScreen(
                        proxy = container.tileProxy,
                        session = null,
                        layer = layer,
                        units = system,
                        predictor = null,
                        phoneLocation = container.phoneLocation,
                        googleAvailable = container.googleMapsAvailable,
                        onManageOffline = { route = "offline" },
                        savedLandings = if (shown) landings else emptyList(),
                        centerRequest = center,
                    )
                },
                panel = {
                    SavedLandingsPanel(
                        landings = landings,
                        shown = shown,
                        onShownChange = { shown = it },
                        phone = phone,
                        system = system,
                        onSelect = { l -> centerOn(l, ++nonce)?.let { center = it } },
                    )
                },
            )
        }
        "offline" -> OfflineMapsScreen(
            container = container,
            onBack = { route = "map" },
            onAdd = { route = "save" },
        )
        else -> SaveAreaScreen(
            container = container,
            initialCenter = center?.let { LatLng(it.lat, it.lon) }
                ?: phone?.let { LatLng(it.lat, it.lon) }
                ?: LatLng(39.8283, -98.5795),
            onDone = { route = "offline" },
        )
    }
}
