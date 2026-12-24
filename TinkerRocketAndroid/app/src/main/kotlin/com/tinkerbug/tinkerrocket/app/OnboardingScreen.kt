package com.tinkerbug.tinkerrocket.app

import com.tinkerbug.tinkerrocket.R
import androidx.compose.foundation.Image
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.session.BoardText
import com.tinkerbug.tinkerrocket.session.DeviceIdentityPusher
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.NetworkIdentity
import com.tinkerbug.tinkerrocket.session.RocketPick
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.VALID_ROCKET_IDS
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch

/**
 * #1057: first-launch onboarding — the operator picks a network name before
 * the scanner is reachable, exactly as iOS gates DashboardView behind
 * OnboardingView.
 *
 * Why it matters, precisely: the app's network ID starts at 0, which is ALSO
 * the firmware's factory default, so an all-factory fleet is internally
 * consistent and telemetry flows — the break is a MIXED fleet. Provision a
 * rocket from iOS onto a non-zero ID, then set the base station up from the
 * Android phone: Android is still on 0, pushes nothing, the base station stays
 * at 0, and the two no longer talk. Every mismatch surface in Device Manager
 * is also gated off while the app's ID is 0 (`if (networkId > 0)`), so nothing
 * on screen says why.
 *
 * The ID is derived from the name (FNV-1a, 0 remapped to 1 — see
 * [NetworkIdentity.networkIdForName]), so the same name yields the same ID on
 * both phones and the preview here is the value that actually goes on the air.
 */
@Composable
fun OnboardingScreen(onContinue: (String) -> Unit) {
    var nameInput by remember { mutableStateOf("") }
    val trimmed = nameInput.trim()
    Column(
        Modifier.fillMaxSize().padding(32.dp),
        verticalArrangement = Arrangement.spacedBy(24.dp, Alignment.CenterVertically),
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Image(
            painterResource(R.drawable.tinkerbug_logo),
            contentDescription = "Tinkerbug Robotics",
            modifier = Modifier.height(80.dp),
        )
        Text("Welcome to TinkerRocket", style = MaterialTheme.typography.headlineSmall)
        Text(
            "Name your network. It keeps your rockets and base stations separate from " +
                "others at the field.",
            style = MaterialTheme.typography.bodyMedium,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
            textAlign = TextAlign.Center,
        )
        Column(Modifier.fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Network name", style = MaterialTheme.typography.titleSmall)
            OutlinedTextField(
                value = nameInput,
                onValueChange = { nameInput = it },
                singleLine = true,
                placeholder = { Text("e.g. My Backyard, Skyhawks Club") },
                modifier = Modifier.fillMaxWidth(),
            )
            if (trimmed.isNotEmpty()) {
                // The ID is what actually goes over the air (iOS shows the
                // same preview) — devices are set to it during provisioning.
                Text(
                    "Network ID: ${NetworkIdentity.networkIdForName(trimmed)}",
                    style = MaterialTheme.typography.bodySmall,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
        Button(
            onClick = { onContinue(trimmed) },
            enabled = trimmed.isNotEmpty(),
            modifier = Modifier.fillMaxWidth(),
        ) { Text("Continue") }
    }
}

/**
 * #1057: the first-connect provisioning sheet (iOS `DeviceProvisioningSheet`).
 * Raised once per device, when its `config_identity` readback lands and the
 * registry has never marked it provisioned — the moment the app can push its
 * own network ID onto a factory-default board.
 *
 * Save pushes name, network ID and (flight computers only) board ID; Skip
 * pushes nothing. Either way the device is marked provisioned so it stops
 * prompting — Device Manager stays the place to change any of it later, and
 * forgetting a device there makes it "treated as new the next time it
 * connects", which that screen has always promised and could not deliver until
 * now.
 *
 * docs/plans/rockets-and-devices.md: a flight computer is also put in a
 * rocket here — an existing one, or a new one (the default when there are
 * none), named after the board unless the user names it.  With rockets to
 * choose from nothing is pre-chosen and Save waits for the user's pick.
 * What the choice does to the board stays in view: Save is its confirm.
 * Skip puts it in a new rocket named after it.  A board already in a rocket
 * starts on it and keeps it unless another is chosen.
 *
 * #1676: [initialRocketId] is the board's own ID only while nobody else holds
 * it (`KnownDeviceStore.provisioningRocketID`), and an ID typed over one in
 * [takenRocketIds] gets a warning, as on iOS.
 */
@Composable
fun DeviceProvisioningDialog(
    unitId: String,
    initialName: String,
    initialRocketId: Int,
    isBaseStation: Boolean,
    appNetworkId: Int,
    store: KnownDeviceStore,
    pusher: DeviceIdentityPusher?,
    onDone: () -> Unit,
    rockets: RocketProfileStore? = null,
    fleetScope: CoroutineScope? = null,
    /** IDs other boards on the target network hold (registry + rockets heard). */
    takenRocketIds: Set<Int> = emptySet(),
    /** What kind of flight computer it is, once it has said. */
    family: BoardFamily? = null,
    /** It takes settings now ([rememberCanTakeSettings]). */
    canTake: Boolean = false,
) {
    var nameInput by remember(unitId) { mutableStateOf(initialName) }
    var rocketIdInput by remember(unitId) {
        mutableStateOf(if (initialRocketId > 0) initialRocketId.toString() else "1")
    }
    val rocketId = rocketIdInput.toIntOrNull()
    val rocketList by (
        rockets?.rockets ?: kotlinx.coroutines.flow.MutableStateFlow(emptyList())
        ).collectAsState()
    val currentRocket = rockets?.rocketOfBoard(unitId)?.id
    val choosesRocket = !isBaseStation && rockets != null && fleetScope != null
    // Never a silent guess: the board's rocket, New rocket when there are
    // none, otherwise nothing until the user picks (Save waits for it).
    var rocketChoice by remember(unitId) { mutableStateOf(RocketPick.default(currentRocket, rocketList.size)) }
    var newRocketName by remember(unitId) { mutableStateOf(initialName) }
    var newRocketNameEdited by remember(unitId) { mutableStateOf(false) }

    fun putInRocket(choice: RocketPick, newName: String, boardName: String) {
        val st = rockets ?: return
        val scope = fleetScope ?: return
        scope.launch {
            val rid = (choice as? RocketPick.Existing)?.rocketId
                ?: st.addRocket(newName.ifBlank { boardName }).id
            st.moveBoard(unitId, rid)
        }
    }

    AlertDialog(
        onDismissRequest = { /* deliberate: Skip or Save, so the choice is recorded */ },
        title = {
            if (isBaseStation) {
                Text("Set up this device")
            } else {
                Row(
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    BoardIcon(Modifier.size(28.dp))
                    Text(BoardText.setupTitle(family))
                }
            }
        },
        text = {
            ChoicesOverWords(
                chosen = rocketChoice,
                words = if (!choosesRocket) null else {
                    {
                        if (rocketChoice == RocketPick.New) {
                            NewRocketName(newRocketName) { newRocketName = it; newRocketNameEdited = true }
                        }
                        val board = BoardToMove(
                            unitId, nameInput.trim().ifEmpty { initialName }, family, connected = true, canTake,
                        )
                        RocketChoiceCaption(board, rocketChoice, rockets)
                    }
                },
            ) {
                SettingsCaption("First connection. Name this device and add it to your network.")
                OutlinedTextField(
                    value = nameInput,
                    onValueChange = {
                        nameInput = it
                        // The new rocket is named after the board until named itself.
                        if (!newRocketNameEdited) newRocketName = it
                    },
                    singleLine = true,
                    label = { Text("Name") },
                )
                if (!isBaseStation) {
                    OutlinedTextField(
                        value = rocketIdInput,
                        onValueChange = { rocketIdInput = it.filter { c -> c.isDigit() }.take(3) },
                        singleLine = true,
                        label = { Text("Board ID") },
                        // #1650: cmd 42 refuses 0 and 255 without a word,
                        // so 255 here was stored and never taken.
                        isError = rocketId == null || rocketId !in VALID_ROCKET_IDS,
                        supportingText = {
                            Text(
                                if (rocketId != null && rocketId in takenRocketIds) {
                                    "Another board on this network uses ID $rocketId"
                                } else {
                                    "1–254, unique within your network. With transmit slots on, " +
                                        "each board gets its own slot."
                                },
                                color = if (rocketId != null && rocketId in takenRocketIds) {
                                    com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
                                } else {
                                    androidx.compose.ui.graphics.Color.Unspecified
                                },
                            )
                        },
                    )
                }
                if (appNetworkId > 0) SettingsCaption("Saving puts this device on network ID $appNetworkId.")
                if (choosesRocket) {
                    Text("Rocket", style = MaterialTheme.typography.titleSmall)
                    RocketChoice(rocketList, rocketChoice, { rocketChoice = it }, currentRocket)
                }
            }
        },
        confirmButton = {
            TextButton(
                enabled = nameInput.isNotBlank() && (isBaseStation || rocketId in VALID_ROCKET_IDS) &&
                    (!choosesRocket || rocketChoice.isComplete(newRocketName)),
                onClick = {
                    store.setName(nameInput.trim(), unitId, pusher)
                    // #150: only a real ID is pushed — 0 is the app's "unset"
                    // sentinel and the firmware's factory default at once.
                    if (appNetworkId > 0) store.setNetworkId(appNetworkId, unitId, pusher)
                    if (!isBaseStation) rocketId?.let { store.setRocketId(it, unitId, pusher) }
                    store.markProvisioned(unitId)
                    rocketChoice?.takeIf { choosesRocket }?.let { putInRocket(it, newRocketName.trim(), nameInput.trim()) }
                    onDone()
                },
            ) { Text("Save") }
        },
        dismissButton = {
            TextButton(onClick = {
                store.markProvisioned(unitId)
                // Skip: a new rocket named after the board, unless it is in one.
                if (choosesRocket && currentRocket == null) putInRocket(RocketPick.New, initialName, initialName)
                onDone()
            }) { Text("Skip") }
        },
    )
}
